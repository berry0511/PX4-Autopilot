#pragma once

#include "QuadRateLoop.hpp"
#include <parameters/param.h>
#include <float.h>
#include <lib/ringbuffer/TimestampedRingBuffer.hpp>
#include <ControlAllocationPseudoInverse.hpp>
#include <uORB/topics/kty_allocation_geometry.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/vehicle_torque_setpoint.h>

namespace kty
{
// ControlAllocatorStatus has no sample ID and is rate limited. Project the
// actual allocated motor sample with PX4's geometry and normalization instead.
// Never call allocate(): only the stock control_allocator computes motors.
class NativeAllocation : private ControlAllocationPseudoInverse
{
public:
	// The allocator may finish after a newer demand was sent. Match the
	// exact sample, not the nearest older entry (a skipped tick was not sent).
	struct FeedbackWindow {
		struct Stamp {
			uint64_t time_us{};
			double scale{1.};
			matrix::Vector3d response{1., 1., 1.};
			uint64_t tick{}; // model phase, not the actuator sample ID
			uint64_t published{}, previous{};
			double environment{1.};
		};
		TimestampedRingBuffer<Stamp, 4> sent;
		uint64_t received{}, tick{}, published{}, previous{};
		double scale{}, environment{1.};
		matrix::Vector3d response{1., 1., 1.};

		void reset()
		{
			sent.reset();
			received = tick = published = previous = 0;
			scale = 0.;
			environment = 1.;
			response = {1., 1., 1.};
		}

		bool accept(uint64_t stamp, uint64_t observer_time)
		{
			if (stamp <= received || stamp >= observer_time) { return false; }

			uint8_t idx = sent.get_newest_index();

			for (int i = 0; i < sent.entries(); ++i) {
				if (sent[idx].time_us == stamp) {
					received = stamp;
					tick = sent[idx].tick;
					published = sent[idx].published;
					previous = sent[idx].previous;
					scale = sent[idx].scale;
				environment = sent[idx].environment;
					response = sent[idx].response;
					return true;
				}

				idx = sent.prev(idx);
			}

			return false;
		}
	};


	const matrix::Vector3d &baseGain() const { return _model.gain; }
	float referenceVoltage() const { return _parameters[7]; }
	bool physicalModel() const { return _model.physical; }

	bool updateModelParameters()
	{
		// Reassess the declared hover point for the next standby receipt.
		// A parameter change must not revoke an in-flight command.
		updateTrim();
		ModelParameters p{};
		if (!readModel(p)) { return true; }

		// THR_MDL_FAC is live in FunctionMotors. Do not fit a command from
		// the previous curve to a measurement on the new one. This also
		// drops pending fits for the reference (unit slope) profile.
		if (fabsf(p[6] - _parameters[6]) > 0.f) {
			// Output drivers poll parameter_update at 1 s intervals. Exclude
			// the poll interval plus one normal 50 ms backup from fitting.
			// This is not an acknowledgement from the output driver.
			_curve_transition_end = hrt_absolute_time() + 1050000;
			_parameters[6] = p[6];
			_model.inverse = p[6] > FLT_EPSILON && p[6] <= 1.f ? p[6] : 0.f;
			_window.reset();
			_applied = {};
			_applied.missing = true;
			_new_geometry = true;
		}

		for (unsigned i = 0; i < model_count; ++i) {
			if (fabsf(p[i] - _parameters[i]) > 0.f) { return true; }
		}

		return false;
	}

	bool configure()
	{
		// Geometry arrives independently of module startup. Validate the
		// power profile now; only refreshGeometry can make feedback valid.
		return readModel(_parameters) && configureDynamics(false);
	}

	bool trimReady() const { return _valid && _trim_ok; }
	bool waitingForGeometry() const { return !_seen_geometry; }

	bool readyAt(uint64_t observation)
	{
		return trimReady() && observation > _geometry_stamp && !_geometry.updated();
	}

	static int32_t mixingMode()
	{
		int32_t mode{}, method{};
		// Multirotor AUTO selects sequential desaturation. Plain
		// pseudo-inverse clips directly regardless of MC_AIRMODE.
		if (param_get(param_find("CA_METHOD"), &method) != PX4_OK) { return unknown_mode; }
		if (method == 0) { return -1; }

		const bool sequential = method == 1 || method == 2;
		return sequential && param_get(param_find("MC_AIRMODE"), &mode) == PX4_OK
			   && mode >= 0 && mode <= 2 ? mode : unknown_mode;
	}

	bool refreshGeometry(uint64_t notice = 0)
	{
		if (notice || _requested_mode == unknown_mode) {
			const int32_t requested = mixingMode();

			if (requested != _requested_mode) {
				_requested_mode = requested;
				_mode_notice = notice;
				_airmode = unknown_mode;
			}
		}

		const unsigned previous = _geometry.get_last_generation();
		kty_allocation_geometry_s g{};

		if (!_geometry.update(&g)) { return _valid; }

		_seen_geometry = true;

		if (!g.timestamp || g.timestamp <= _geometry_stamp || g.timestamp > hrt_absolute_time()) {
			_valid = false;
			return false;
		}

		// A withdrawal also retires every older snapshot.
		_geometry_stamp = g.timestamp;

		if (!g.valid) {
			_valid = false;
			return false;
		}

		// A skipped publication can hide A -> B -> A. Even if the final
		// values match, queued feedback cannot be attributed to A.
		bool changed = !_valid || _geometry.get_last_generation() != previous + 1u;

		for (int axis = 0; axis < NUM_AXES; ++axis) {
			for (int motor = 0; motor < geometry_columns; ++motor) {
				const float value = g.effectiveness[geometry_columns * axis + motor];

				if (!std::isfinite(value)) {
					_valid = false;
					return false;
				}

				changed |= fabsf(value - _matrix(axis, motor)) > 0.f;
				_matrix(axis, motor) = value;
			}
		}

		// A new parameter value is not a receipt for a queued matrix.
		// Until epochs agree, budget for both mixing orders, with no
		// rise or temporary yaw allowance. This never revokes readiness.
		const int32_t current = mixingMode();
		_airmode = current == _requested_mode && g.timestamp > _mode_notice ? current : unknown_mode;

		if (!changed) { return true; }

		_window.reset();
		_applied = {};
		// No command can be attributed to the new geometry yet. Keep
		// unknown drive distinct from clear()'s deliberate stopped state.
		_applied.missing = true;
		_new_geometry = true;
		_valid = false;

		// This snapshot already includes PX4 weak-row removal. Check
		// actual control authority below, not a second coefficient cutoff.
		const int axes[]{ROLL, PITCH, YAW, THRUST_Z};

		ActuatorVector max{};
		max.setAll(1.f);
		setActuatorMax(max);
		setActuatorMin({});
		setNormalizeRPY(true);
		setEffectivenessMatrix(_matrix, {}, {}, geometry_columns, true);
		updatePseudoInverse();
		// Preserve the existing projection check pending the separate
		// allocation-feedback contract review.
		for (int axis : axes) {
			for (int row : axes) {
				float projected = 0.f;
				for (int i = 0; i < numConfiguredActuators(); ++i) { projected += _matrix(row, i) * _mix(i, axis); }

				const float expected = row == axis ? 1.f : 0.f;
				if (!(fabsf(projected * _control_allocation_scale(row) - expected) < .01f)) { return false; }
			}
		}

		_valid = configureDynamics(true);
		updateTrim();
		return _valid;
	}

	using Mix = matrix::Matrix<float, NUM_ACTUATORS, NUM_AXES>;

	// Evaluate the actual normalized allocation path at zero requested
	// moment, not a different actuator vector from a null-space solver.
	// Current PX4 multirotor snapshots have zero control trim. Return
	// symmetric authority on the least capable of R/P/Y/collective.
	static float trimMargin(const Mix &mix, int count, const ActuatorVector &trim, const ActuatorVector &lo,
				const ActuatorVector &hi, float collective)
	{
		if (count <= 0 || count > NUM_ACTUATORS || !(collective > 0.f && collective < 1.f)) { return 0.f; }

		float margin = fminf(collective, 1.f - collective);

		const int axes[]{ROLL, PITCH, YAW, THRUST_Z};

		for (int axis : axes) {
			bool active = false;

			for (int i = 0; i < count; ++i) {
				const float value = trim(i) - mix(i, THRUST_Z) * collective;
				const float change = fabsf(mix(i, axis));

				if (!std::isfinite(value) || !std::isfinite(change) || !(value >= lo(i) && value <= hi(i))) {
					return 0.f;
				}

				if (change > 0.f) {
					active = true;
					const float spare = fminf(value - lo(i), hi(i) - value);
					margin = fminf(margin, spare / change);
				}
			}

			if (!active) { return 0.f; }
		}

		return margin;
	}

	// Ordinary MAX rise budget. The native sequential allocator may mix
	// R/P before adding yaw, so BOTH intermediate and final demands must
	// fit. Retain the common collective interval, not just its scale.
	// lo <= trim + lift * c + differential * scale <= hi.
	struct Envelope {
		float roll_pitch{};
		float yaw_scale{};
		float collective{};

		double published(double requested) const
		{
			return collective < float(.01 * requested) ? 100. * double(collective) : requested;
		}
	};

	static Envelope envelope(const Mix &mix, int count, const ActuatorVector &trim, const ActuatorVector &lo,
				    const ActuatorVector &hi, float roll, float pitch, float turn, float collective, double hover, int32_t airmode)
	{
		if (count <= 0 || count > NUM_ACTUATORS) { return {}; }

		const bool rise = airmode == 1 || airmode == 2;
		const double limit = rise ? fmax(double(collective), fmin(.5, .0085 * fmax(0., hover))) : double(collective);
		struct Interval { double low, high, slope; };
		Interval bounds[NUM_ACTUATORS + 1];
		bounds[0] = {0., limit, 0.};
		int lines = 1;
		const auto add = [&](double lift, double lower, double upper, double change) {
			const double inverse = 1. / lift;
			bounds[lines++] = {(lift > 0. ? lower : upper) * inverse,
					  (lift > 0. ? upper : lower) * inverse, -change * inverse};
		};

		// All lower lines must remain below all upper lines at one
		// collective. The origin is feasible before each axis group.
		const auto feasible = [&](double factor) {
			for (int i = 0; i < lines; ++i) {
				for (int j = 0; j < lines; ++j) {
					const double closing = bounds[i].slope - bounds[j].slope;
					const double gap = bounds[j].high - bounds[i].low;

					if (closing > 0. && closing * factor > gap) { factor = gap / closing; }
				}
			}

			return fmax(0., factor);
		};

		double scale = 1.;
		// Plain inverse and full airmode mix all axes together. Yaw
		// can itself make an otherwise saturated R/P request feasible.
		bool fits = airmode == -1 || airmode == 2;

		for (int i = 0; i < count; ++i) {
			const double lift = -double(mix(i, THRUST_Z));
			const double d = double(mix(i, ROLL)) * double(roll) + double(mix(i, PITCH)) * double(pitch);
			const double lower = double(lo(i)) - double(trim(i));
			const double upper = double(hi(i)) - double(trim(i));

			if (!(lower <= 0. && upper >= 0.) || !std::isfinite(d) || !std::isfinite(lift)) { return {}; }

			if (fits) {
				const double full = d + lift * double(collective) + double(mix(i, YAW)) * double(turn);
				fits = full >= lower && full <= upper;
			}

			// SequentialDesaturation::computeDesaturationGain skips
			// |lift| < .2. Such a rotor cannot request a rise by itself.
			// Do not rely on a rise for that side of its interval.
			if (rise && fabs(lift) < double(.2f)) {
				if (lift > 0. && d < 0.) {
					scale = fmin(scale, (lower - lift * double(collective)) / d);

				} else if (lift < 0. && d > 0.) {
					scale = fmin(scale, (upper - lift * double(collective)) / d);
				}
			}

			if (lift > 0. || lift < 0.) {
				add(lift, lower, upper, d);

			} else if (d > 0.) {
				scale = fmin(scale, upper / d);

			} else if (d < 0.) {
				scale = fmin(scale, lower / d);
			}
		}

		if (fits) { return {1.f, 1.f, collective}; }

		scale = feasible(scale);

		// At a saturated R/P vertex, nominally parallel yaw constraints
		// can cross solely due to float mixing/normalization roundoff.
		// Reserve a few float ulps inward, never widen actuator limits.
		if (scale < 1. && fabsf(turn) > 0.f) { scale *= 1. - 4. * double(FLT_EPSILON); }

		// Preserve the requested collective whenever it belongs to the
		// interval. Any upward correction is left entirely to PX4.
		double minimum = 0., maximum = limit;

		for (int i = 1; i < lines; ++i) {
			minimum = fmax(minimum, bounds[i].low + scale * bounds[i].slope);
			maximum = fmin(maximum, bounds[i].high + scale * bounds[i].slope);
		}

		const double reference = fmax(minimum, fmin(maximum, double(collective)));
		const double sent = fmin(reference, double(collective));
		double yaw_limit = 1.;
		lines = 1;

		// In full airmode PX4 mixes yaw *before* desaturating lift.
		// Keep all of that available interval, including the original
		// common point. In modes 0/1 mixYaw allows a temporary 15%
		// overshoot, then reduces lift. Require final feasibility at
		// a single reduced collective. No such margin for direct clip.
		const bool separate_yaw = airmode == 0 || airmode == 1;

		if (separate_yaw) { bounds[0].high = reference; }

		for (int i = 0; i < count; ++i) {
			const double differential = double(mix(i, ROLL)) * double(roll) + double(mix(i, PITCH)) * double(pitch);
			const double neutral = double(trim(i)) + scale * differential;
			const double lift = -double(mix(i, THRUST_Z));
			const double change = double(mix(i, YAW)) * double(turn);
			const double lower = double(lo(i)) - neutral;
			const double upper = double(hi(i)) - neutral;

			if ((separate_yaw || airmode == 2) && fabs(lift) > 0.) { add(lift, lower, upper, change); }

			if (airmode != 2 || fabs(lift) < double(.2f)) {
				const double fixed = lift * (airmode == 2 ? sent : reference);

				if (change > 0.) {
					const double extra = separate_yaw && lift >= double(.2f)
							     ? double(.15f) * (double(hi(i)) - double(lo(i))) : 0.;
					yaw_limit = fmin(yaw_limit, (upper + extra - fixed) / change);

				} else if (change < 0.) {
					yaw_limit = fmin(yaw_limit, (lower - fixed) / change);
				}
			}
		}

		const float yaw_scale = float(feasible(yaw_limit));

		// The final yaw can relieve a rotor that was limiting R/P
		// before yaw. Only simultaneous mixers may use that relief.
		// Refit at the published lift and yaw, not a hypothetical rise.
		if ((airmode == -1 || airmode == 2) && scale < 1. && yaw_scale > 0.f && fabsf(turn) > 0.f) {
			double low = scale, high = 1.;

			for (int i = 0; i < count; ++i) {
				const double fixed = double(trim(i)) - double(mix(i, THRUST_Z)) * double(float(sent))
						     + double(mix(i, YAW)) * double(yaw_scale * turn);
				const double d = double(mix(i, ROLL)) * double(roll) + double(mix(i, PITCH)) * double(pitch);
				const double lower = double(lo(i)) - fixed;
				const double upper = double(hi(i)) - fixed;

				if (d > 0. || d < 0.) {
					low = fmax(low, (d > 0. ? lower : upper) / d);
					high = fmin(high, (d > 0. ? upper : lower) / d);

				} else if (lower > 0. || upper < 0.) {
					high = 0.;
					break;
				}
			}

			if (high >= low) { scale = high; }
		}

		return {float(scale), yaw_scale, float(sent)};
	}

	Envelope boundRollPitch(const QuadRateLoop::Command &trace) const
	{
		return envelope(_mix, numConfiguredActuators(), _actuator_trim, _actuator_min, _actuator_max,
				float(trace.request(0) * rp), float(-trace.request(1) * rp), float(-trace.request(2) * yaw),
				float(trace.throttle * .01), trace.hover, _airmode);
	}

	bool publish(const QuadRateLoop::Command &trace, uint64_t now, uint64_t sample, const Envelope &bound)
	{
		vehicle_torque_setpoint_s torque{};
		vehicle_thrust_setpoint_s thrust{};
		torque.timestamp = thrust.timestamp = now;
		torque.timestamp_sample = thrust.timestamp_sample = sample;
		// FLU -> FRD. MAX uses percentage points over the 90-point active
		// span; PX4's normalized X roll/pitch basis is 1/sqrt(2).
		torque.xyz[0] = static_cast<float>(trace.request(0) * rp) * bound.roll_pitch;
		torque.xyz[1] = static_cast<float>(-trace.request(1) * rp) * bound.roll_pitch;
		torque.xyz[2] = static_cast<float>(-trace.request(2) * yaw) * bound.yaw_scale;
		thrust.xyz[2] = -bound.collective;

		if (!matrix::Vector3f(torque.xyz).isAllFinite() || !std::isfinite(thrust.xyz[2])) { return false; }

		// The torque publication schedules the allocator.
		if (!_thrust.publish(thrust) || !_torque.publish(torque)) { return false; }

		const uint64_t previous = _window.sent.empty() ? 0 : _window.sent[_window.sent.get_newest_index()].tick;
		_window.sent.push({sample, trace.scale, trace.response, trace.allocation_time, now, previous, trace.environment});
		return true;
	}

	// No IMU sample, no entry in the flight feedback window. The allocator
	// wakes on torque, so zero the collective first, as for live commands.
	bool publishZero(uint64_t now)
	{
		vehicle_thrust_setpoint_s thrust{};
		vehicle_torque_setpoint_s torque{};
		thrust.timestamp = torque.timestamp = now;
		const bool thrust_ok = _thrust.publish(thrust);
		return _torque.publish(torque) && thrust_ok;
	}

	void clear(uint64_t now)
	{
		if (!_window.sent.empty()) { publishZero(now); }

		_window.reset();
		_applied = {};
	}

	// Accumulate sample-to-first-consumption ages, not just publication times.
	void diagnostics(float *d) const
	{
		d[38] = float(_received);
		d[39] = float(_late);
		d[40] = float(_oldest);
		d[41] = float(_age);
		d[42] = float(_model.physical);
		d[43] = float(_model.tau);
		d[47] = float(_invalid);
		d[48] = float(_expired);
		d[49] = float(_held_age);
		d[50] = float(_held_max);
	}

	void feedback(QuadRateLoop::Sample &sample, uint64_t now)
	{
		sample.dynamics = _model;
		if (_curve_transition_end && sample.time_us <= _curve_transition_end + 2 * Timing::period_us * Timing::control_divisor) {
			sample.environment_unsettled = true;
		}
		sample.geometry_changed = _new_geometry;
		_new_geometry = false;
		sample.learning = nullptr;

		actuator_motors_s motors{};

		const bool received = !_window.sent.empty() && _motors.copy(&motors);

		// Check after copying, including when no new motor result exists.
		// Neither the cached drive nor a delayed fit belongs to a known
		// geometry in this interval. refreshGeometry() consumes the update.
		if (_geometry.updated()) {
			_window.reset();
			_applied = {};
			_applied.missing = true;
			sample.applied = _applied;
			sample.geometry_changed = true;
			return;
		}

		if (received && _window.accept(motors.timestamp_sample, now)) {
			ActuatorVector values{};
			bool interior = true;

			for (int i = 0; i < numConfiguredActuators(); ++i) {
				values(i) = motors.control[i];

				if (!(values(i) >= 0.f && values(i) <= 1.f)) {
					++_invalid;
					_applied = {};
					sample.applied = {};
					sample.applied.missing = true;
					return;
				}

				interior &= values(i) > 0.f && values(i) < 1.f;
			}

			_applied.missing = false;
			_applied.scale = _window.scale;
			_applied.environment = _window.environment;
			_applied.response = _window.response;
			_applied.interior = interior;
			_applied.sample = _window.tick;
			_applied.previous = _window.previous;
			_applied.completed = motors.timestamp >= _window.published && motors.timestamp <= now ? motors.timestamp : 0;
			_age = now - motors.timestamp_sample;
			_first_read = now;
			++_received;
			if (sample.time_us > _window.tick + Timing::period_us) { ++_late; }
			if (_age > _oldest) { _oldest = _age; }

			setActuatorSetpoint(values);
			const auto applied = getAllocatedControl();
			_applied.realized = matrix::Vector3d{double(applied(ROLL)) / rp, -double(applied(PITCH)) / rp, -double(applied(YAW)) / yaw};
			_applied.collective = fmax(0., -100. * double(applied(THRUST_Z)));
		}

		sample.applied = _applied;
		_held_age = _applied.sample && _window.received <= now ? now - _window.received : 0;
		if (_held_age > _held_max) { _held_max = _held_age; }

		// Only predict through the expected control hold, including
		// the divider tick. Unknown force is not a stop or a revoke.
		// A transport shift of one observer tick can still produce a
		// complete ordered stream. Never extend a hold on duplicate receipt.
		constexpr uint64_t tick = Timing::period_us;
		constexpr uint64_t span = tick * Timing::control_divisor;
		// Learning may pair a timely result with a later gyro observation.
		// No relaxation of the drive/ESO/flight detection horizon below.
		if (_applied.sample && _window.published && _applied.completed >= _window.published
		    && _applied.completed - _window.published <= 2 * tick && sample.time_us > _applied.sample
		    && sample.time_us - _applied.sample <= 2 * span) {
			sample.learning = &_applied;
		}
		if (!_window.sent.empty() && (!_held_age || !_window.published || _first_read < _window.published
		    || _first_read - _window.published > 2 * tick || now < _first_read || now - _first_read >= span
		    || !_applied.sample || _applied.sample >= sample.time_us || sample.time_us - _applied.sample > span + tick)) {
			sample.applied = {};
			sample.applied.missing = true;
			++_expired;
		}
	}

private:
	uint64_t _first_read{}, _curve_transition_end{};
	// The current message has no applied-count field. Never infer one
	// from a pending parameter or from which motor values happen to be finite.
	static constexpr int geometry_columns = sizeof(kty_allocation_geometry_s::effectiveness) / sizeof(float) / NUM_AXES;
	static_assert(geometry_columns > 0 && geometry_columns <= actuator_motors_s::NUM_CONTROLS, "geometry size");

	void updateTrim()
	{
		float hover{};
		_trim_ok = _valid && param_get(param_find("MPC_THR_HOVER"), &hover) == PX4_OK
			   && trimMargin(_mix, numConfiguredActuators(), _actuator_trim, _actuator_min, _actuator_max, hover) > 0.f;
	}

	static constexpr unsigned model_count = 11;
	using ModelParameters = float[model_count];

	static bool readModel(ModelParameters &p)
	{
		const char *names[]{"KTY_JXX", "KTY_JYY", "KTY_JZZ", "KTY_MOT_TAU",
				    "KTY_MOT_IDLE", "KTY_MOT_QUAD", "THR_MDL_FAC", "KTY_VREF",
				    "KTY_B_ROLL", "KTY_B_PITCH", "KTY_B_YAW"};
		static_assert(sizeof(names) / sizeof(names[0]) == model_count, "model parameter count");
		for (unsigned i = 0; i < model_count; ++i) {
			if (param_get(param_find(names[i]), &p[i]) != PX4_OK || !std::isfinite(p[i])) { return false; }
		}

		return true;
	}

	bool configureDynamics(bool have_geometry)
	{
		// The generic real board has no known airframe. Keep the declared
		// MAX reference profile for all-zero inertia; never infer X500 from
		// the board ID or silently accept a partial physical description.
		// The physical profile is fixed; only PX4 inverse compensation is live.
		const auto &p = _parameters;
		_model = {};
		if (!(p[3] >= .004f && p[3] <= .5f && p[6] >= 0.f && p[6] <= 1.f
		      && (fabsf(p[7]) <= 0.f || (p[7] > 7.f && p[7] <= 100.f)))) { return false; }

		// Rotor response is independent of how the baseline gain was obtained.
		_model.tau = p[3];

		if (fabsf(p[0]) + fabsf(p[1]) + fabsf(p[2]) <= 0.f) {
			return _model.setReference(p[8], p[9], p[10]);
		}

		if (!QuadRateLoop::Dynamics::validInertia(p[0], p[1], p[2])) { return false; }

		if (!(p[4] >= 0.f && p[4] <= .5f
		      && p[5] >= 0.f && p[5] <= 1.f)) { return false; }

		_model.idle = p[4];
		_model.quadratic = p[5];
		_model.inverse = p[6] > FLT_EPSILON ? p[6] : 0.f;

		_model.physical = true;
		if (!have_geometry) { return true; }

		// Native normalized torque -> differential drive -> Nm ->
		// angular acceleration. FRD/FLU signs cancel on the diagonal.
		// A common drive curve scales all four rotors at the hover point.
		for (int axis = 0; axis < 3; ++axis) {
			double moment = 0.;

			for (int i = 0; i < numConfiguredActuators(); ++i) {
				moment += double(_matrix(axis, i)) * double(_mix(i, axis));
			}

			const double gain = moment * (axis == YAW ? yaw : rp) / double(p[axis]);

			if (!(gain > 0. && std::isfinite(gain))) { return false; }

			_model.gain(axis) = gain;
		}

		return true;
	}

	ModelParameters _parameters{};
	QuadRateLoop::Dynamics _model{};
	uint64_t _age{}, _oldest{}, _held_age{}, _held_max{};
	unsigned _expired{};
	unsigned _received{}, _late{}, _invalid{};
	static constexpr double rp = 1.4142135623730951 / 90.;
	static constexpr double yaw = .5 / 90.;
	uORB::Subscription _geometry{ORB_ID(kty_allocation_geometry)};
	uint64_t _geometry_stamp{};
	static constexpr int32_t unknown_mode = -2;
	uint64_t _mode_notice{};
	int32_t _requested_mode{unknown_mode};
	int32_t _airmode{unknown_mode};
	bool _valid{}, _new_geometry{}, _trim_ok{}, _seen_geometry{};
	matrix::Matrix<float, NUM_AXES, NUM_ACTUATORS> _matrix{};
	QuadRateLoop::Applied _applied{};
	FeedbackWindow _window{};
	uORB::Publication<vehicle_torque_setpoint_s> _torque{ORB_ID(vehicle_torque_setpoint)};
	uORB::Publication<vehicle_thrust_setpoint_s> _thrust{ORB_ID(vehicle_thrust_setpoint)};
	uORB::Subscription _motors{ORB_ID(actuator_motors)};
};
}
