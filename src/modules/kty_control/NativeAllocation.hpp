#pragma once

#include "QuadRateLoop.hpp"
#include <parameters/param.h>
#include <float.h>
#include <lib/ringbuffer/TimestampedRingBuffer.hpp>
#include <ControlAllocationPseudoInverse.hpp>
#include <lib/kty/CurveReceipt.hpp>
#include <lib/kty/MotorCurve.hpp>
#include <lib/kty/MotorDeadline.hpp>
#include <uORB/KtyAllocationIO.hpp>
#include <uORB/topics/kty_allocation_receipt.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/actuator_armed.h>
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
		return trimReady() && observation > _geometry_stamp;
	}

	// Run even on timer-only wakes (inactive/kill). Losing a snapshot
	// loses evidence, not the previous geometry or a live command.
	bool refreshGeometry()
	{
		collect();
		return _valid;
	}

private:
	using IO = uORB::KtyAllocationIO;

	// Correlate the actual input cursors, not just two matching timestamps.
	template<class T>
	struct Request : uORB::Publication<T> {
		using uORB::Publication<T>::Publication;
		unsigned generation{};

		bool send(const T &msg)
		{
			if (!this->advertised()) { this->advertise(); }

			const auto node = this->_handle;
			const bool known = node && node != uORB::Manager::get_instance();
			const unsigned before = known ? uORB::Manager::updates_available(node, 0) : 0;
			const bool ok = this->publish(msg);
			const unsigned after = ok && known ? uORB::Manager::updates_available(node, 0) : 0;
			generation = after - before == 1u ? after : 0;
			return ok;
		}
	};

	// Keep the same number of candidate requests as the ESO window.
	// A newer send may finish while the previous motor publish is in flight.
	struct Ticket {
		uint64_t owner{}, cycle{}, before{}, stamp{}, sample{}, observer{};
		unsigned missed{}, torque{}, thrust{};
	};

	Ticket &beginRequest(uint64_t stamp, uint64_t sample, uint64_t observer)
	{
		auto &ticket = _pending[_cursor++ % 4];
		ticket = {};
		IO io{};

		if (IO::readAfter(0, 0, io) && io.active) {
			ticket.owner = io.instance;
			ticket.cycle = io.cycle;
			ticket.missed = KtyAllocationSnapshot::missedWrites();
			ticket.before = KtyAllocationSnapshot::readAfter(0, _snapshot) ? _snapshot.sequence : 0;
			ticket.stamp = stamp;
			ticket.sample = sample;
			ticket.observer = observer;
		}

		return ticket;
	}

	void collect()
	{
		IO io{};

		if (!IO::readAfter(0, _consumed, io, true) || !io.active || !io.torque_read || !io.thrust_read
		    || !io.thrust_advanced || !io.output_attempted || !io.generation_known || !io.api_success
		    || !io.torque.generation || !io.thrust_input.generation || io.output.timestamp > hrt_absolute_time()) {
			return;
		}

		for (const auto &ticket : _pending) {
			if (ticket.stamp && io.instance == ticket.owner && io.cycle > ticket.cycle
			    && io.torque.generation == ticket.torque && io.thrust_input.generation == ticket.thrust
			    && io.torque.timestamp == ticket.stamp && io.thrust_input.timestamp == ticket.stamp
			    && io.torque.sample == ticket.sample && io.thrust_input.sample == ticket.sample
			    && io.output.sample == ticket.sample && ticket.sample <= ticket.stamp
			    && io.output.timestamp >= ticket.stamp) {
				complete(io, ticket);
				return;
			}
		}
	}

	void complete(const IO &io, const Ticket &ticket)
	{
		// A successful native torque update necessarily calls allocate().
		// Exactly one record in this bracket, with no missed writer, identifies
		// that calculation even though library and module IDs are unrelated.
		actuator_motors_s motors{};

		if (!_motors.copy(&motors) || _motors.get_last_generation() != io.output.generation
		    || motors.timestamp != io.output.timestamp || motors.timestamp_sample != ticket.sample
		    || !KtyAllocationSnapshot::readAfter(ticket.before, _snapshot)) {
			return;
		}

		// A newer command may already have been sent between this cycle's
		// thrust read and its calculation. If the same poll still owns B
		// after reading A, no later cycle of this owner has started. Move
		// only the lower bound of tickets sent during this poll forward.
		// Never use this adjustment to qualify the current calculation.
		IO end{};

		if (IO::readAfter(0, 0, end) && end.active && end.sequence == io.sequence) {
			for (auto &later : _pending) {
				if (later.owner == io.instance && later.cycle == io.cycle && later.before < _snapshot.sequence) {
					later.before = _snapshot.sequence;
				}
			}
		}

		if (_snapshot.sequence != ticket.before + 1 || KtyAllocationSnapshot::missedWrites() != ticket.missed) {
			return;
		}

		_consumed = io.sequence;
		const auto &g = _snapshot;

		if (!ticket.sample) {
			for (float x : g.control) {
				if (!(fabsf(x) <= 0.f)) { return; }
			}
		}

		// PX4 fills all unused motor slots with NaN. Matrix columns
		// alone can include servos; finite outputs alone can omit a stop.
		uint16_t stopped_mask = 0;

		if (!validMotorGroup(motors, g.count)) {
			actuator_armed_s auth{};

			if (!g.stop_observed || !g.stop_clean || !oneStopped(g.stop_mask, g.count) || g.count > actuator_motors_s::NUM_CONTROLS
			    || !_valid || g.instance != _library || io.instance != _module
			    || _num_actuators != g.count || motors.reversible_flags != _completed.reversible_flags
			    || (g.revision != _revision && !unchangedReload(g))
			    || !_flight_auth.copy(&auth) || !auth.armed || !auth.armed_time
			    || auth.kill || auth.lockdown || auth.termination || auth.force_motor_stop || auth.in_esc_calibration_mode
			    || _full_sample <= math::max(auth.armed_time, auth.authorization_timestamp)
			    || ticket.sample <= _full_sample) {
				return;
			}

			// Only normalize the private projection copy. The native wire
			// value must be NaN at exactly the commanded index. A finite
			// replacement (e.g. de-icing) is not evidence of a stopped rotor.
			stopped_mask = static_cast<uint16_t>(g.stop_mask);

			for (int i = 0; i < g.count; ++i) {
				if (stopped_mask & (1u << i)) {
					if (!std::isnan(motors.control[i])) { return; }

					motors.control[i] = 0.f;
				}
			}

			if (!validMotorGroup(motors, g.count)) { return; }
		}

		// A reversible ESC setting is not a reverse-thrust MAX model.
		for (int i = 0; i < g.count; ++i) {
			if (motors.control[i] < 0.f) { return; }
		}

		for (int i = g.count; i < actuator_motors_s::NUM_CONTROLS; ++i) {
			if (!std::isnan(motors.control[i])) { return; }
		}

		// An unrelated parameter update can reinstall an identical matrix.
		// Only the validated stopped path can advance this anchor in place.
		if (stopped_mask) { _revision = g.revision; }

		_seen_geometry = true;

		if (!_valid || _library != g.instance || _revision != g.revision || _module != io.instance) {
			_valid = false;
			confirmedMotorCount().store(0);
			_window.reset();
			_applied = {};
			_applied.missing = true;
			_completed = {};
			_full_sample = 0;
			_new_geometry = true;
			_geometry_stamp = motors.timestamp;
			_library = g.instance;
			_revision = g.revision;
			_module = io.instance;
			_valid = install(g);
			updateTrim();
		}

		if (!_valid) { return; }

		// A reversible native lower bound does not trigger the
		// forward-only rise budget. Require both mixing stages to fit.
		const unsigned used = (1u << g.count) - 1u;
		_reversible = (motors.reversible_flags & used) != 0;
		_airmode = !g.sequential ? -1 : _reversible ? -2 : g.airmode;
		confirmedMotorCount().store(g.count);
		if (!stopped_mask) { _full_sample = ticket.sample; }

		_completed = motors;
		_motor_generation = io.output.generation;
		kty_allocation_receipt_s proof{};
		proof.full_sample = _full_sample;
		proof.stop_mask = stopped_mask;
		proof.timestamp = motors.timestamp;
		proof.timestamp_sample = ticket.sample;
		proof.request = ticket.stamp;
		proof.observer_sample = readyAt(ticket.observer) ? ticket.observer : 0;
		proof.allocator = g.instance;
		proof.revision = g.revision;
		proof.at_rest = !ticket.sample && stationarySetpoint(motors, g.count);
		proof.motor_generation = io.output.generation;
		proof.motor_count = static_cast<uint8_t>(g.count);
		if (_receipt.publish(proof) && stopped_mask) {
			MotorDeadline::remember(proof);
		}
	}

	bool unchangedReload(const KtyAllocationSnapshot &g) const
	{
		if (g.revision != _revision + 1 || g.count != _num_actuators) { return false; }

		for (int i = 0; i < g.count; ++i) {
			if (!(fabsf(g.minimum[i] - _native_minimum[i]) <= 0.f)
			    || !(fabsf(g.maximum[i] - _actuator_max(i)) <= 0.f)
			    || !(fabsf(g.actuator_trim[i]) <= 0.f)) { return false; }

			for (int j = 0; j < NUM_AXES; ++j) {
				if (!(fabsf(g.effectiveness[j * NUM_ACTUATORS + i] - _matrix(j, i)) <= 0.f)
				    || !(fabsf(g.mix[i * NUM_AXES + j] - _mix(i, j)) <= 0.f)
				    || !(fabsf(g.scale[j] - _control_allocation_scale(j)) <= 0.f)
				    || !(fabsf(g.control_trim[j]) <= 0.f)) { return false; }
			}
		}

		return true;
	}

	bool install(const KtyAllocationSnapshot &g)
	{
		// Adopt the actual mix and scale, including normalization retained
		// across matrix updates. Never solve an independent pseudo-inverse.
		_num_actuators = g.count;
		_matrix.setZero();
		_mix.setZero();

		for (int i = 0; i < g.count; ++i) {
			if (!((fabsf(g.minimum[i]) <= 0.f || fabsf(g.minimum[i] + 1.f) <= 0.f) && fabsf(g.maximum[i] - 1.f) <= 0.f
			      && fabsf(g.actuator_trim[i]) <= 0.f)) { return false; }

			// Keep the existing forward-only model even on reversible
			// channels. Do not alter the native actuator range or flags.
			_native_minimum[i] = g.minimum[i];
			_actuator_min(i) = 0.f;
			_actuator_max(i) = g.maximum[i];
			_actuator_trim(i) = g.actuator_trim[i];

			for (int j = 0; j < NUM_AXES; ++j) {
				const float value = g.effectiveness[j * NUM_ACTUATORS + i];
				const float mix = g.mix[i * NUM_AXES + j];

				if (!std::isfinite(value) || !std::isfinite(mix) || !std::isfinite(g.scale[j])
				    || !(fabsf(g.control_trim[j]) <= 0.f)) { return false; }

				_matrix(j, i) = value;
				_mix(i, j) = mix;
				_control_allocation_scale(j) = g.scale[j];
			}
		}

		_effectiveness = _matrix;
		const int axes[]{ROLL, PITCH, YAW, THRUST_Z};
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

		return configureDynamics(true);
	}

public:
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
		auto bound = envelope(_mix, numConfiguredActuators(), _actuator_trim, _actuator_min, _actuator_max,
				float(trace.request(0) * rp), float(-trace.request(1) * rp), float(-trace.request(2) * yaw),
				float(trace.throttle * .01), trace.hover, _airmode);

		// Reversible channels do not clip negative float roundoff to
		// zero. Reserve a few ulps at the forward-only model boundary.
		if (_reversible) {
			bound.roll_pitch *= 1.f - 8.f * FLT_EPSILON;
			bound.yaw_scale *= 1.f - 8.f * FLT_EPSILON;
		}

		return bound;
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
		auto &ticket = beginRequest(now, sample, 0);
		if (!_thrust.send(thrust) || !_torque.send(torque)) { return false; }
		ticket.thrust = _thrust.generation;
		ticket.torque = _torque.generation;
		_clear_due = true;

		const uint64_t previous = _window.sent.empty() ? 0 : _window.sent[_window.sent.get_newest_index()].tick;
		_window.sent.push({sample, trace.scale, trace.response, trace.allocation_time, now, previous, trace.environment});
		return true;
	}

	// No IMU sample, no entry in the flight feedback window. The allocator
	// wakes on torque, so zero the collective first, as for live commands.
	bool publishZero(uint64_t now, uint64_t observer = 0)
	{
		vehicle_thrust_setpoint_s thrust{};
		vehicle_torque_setpoint_s torque{};
		thrust.timestamp = torque.timestamp = now;
		auto &ticket = beginRequest(now, 0, observer);
		const bool thrust_ok = _thrust.send(thrust);
		const bool ok = _torque.send(torque) && thrust_ok;
		if (ok) {
			ticket.thrust = _thrust.generation;
			ticket.torque = _torque.generation;
			_clear_due = false;
		}

		return ok;
	}

	void clear(uint64_t now)
	{
		// Model/curve invalidation may already have erased every fit.
		// It must not erase the obligation to clear a published command.
		if (_clear_due) { publishZero(now); }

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

		const auto &motors = _completed;
		const bool received = !_window.sent.empty() && motors.timestamp_sample && motors.timestamp <= now;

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
			const auto r = CurveReceipt::read();
			const unsigned count = numConfiguredActuators();

			// This timestamp belongs only to the fit. The observer must keep
			// using the original allocation and its original completion time.
			if (r.success && r.usable && r.owner && r.generation && r.generation == _motor_generation
			    && r.sample == _window.received && motors.timestamp_sample == r.sample
			    && r.published == _applied.completed && r.returned >= r.published && r.returned <= now
			    && count && count <= actuator_motors_s::NUM_CONTROLS && r.mask == (1u << count) - 1
			    && !(r.mapping >> (4 * count)) && fabsf(r.factor - _parameters[6]) <= 0.f) {
				// A failed cached call or a transient second provider can
				// come and go entirely between feedback ticks.
				const bool same = r.sequence == _fit_sequence && r.generation == _fit_generation;
				const bool next = r.sequence == _fit_sequence + 1 && r.generation == _fit_generation + 1;

				if (_fit_owner != r.owner || _fit_mapping != r.mapping || (!same && !next)) {
					sample.environment_unsettled = true;
				}

				_fit_owner = r.owner;
				_fit_mapping = r.mapping;
				_fit_sequence = r.sequence;
				_fit_generation = r.generation;

				_fit = _applied;
				_fit.completed = r.returned;
				sample.learning = &_fit;
			}
		}

		// A null learning pointer alone would fall back to held feedback.
		// Also discard any pending pair when the output cannot be proven.
		if (!sample.learning) { sample.environment_unsettled = true; }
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
	KtyAllocationSnapshot _snapshot{};
	Ticket _pending[4]{};
	unsigned _cursor{};
	uint64_t _consumed{};
	bool _clear_due{};
	uint64_t _geometry_stamp{}, _library{}, _revision{}, _module{};
	int32_t _airmode{-2};
	bool _reversible{};
	uORB::Subscription _flight_auth{ORB_ID(actuator_armed)};
	uint64_t _full_sample{};
	float _native_minimum[NUM_ACTUATORS]{};
	actuator_motors_s _completed{};
	uORB::Publication<kty_allocation_receipt_s> _receipt{ORB_ID(kty_allocation_receipt)};
	bool _valid{}, _new_geometry{}, _trim_ok{}, _seen_geometry{};
	matrix::Matrix<float, NUM_AXES, NUM_ACTUATORS> _matrix{};
	unsigned _motor_generation{}, _fit_generation{};
	uint64_t _fit_owner{}, _fit_mapping{}, _fit_sequence{};
	QuadRateLoop::Applied _applied{}, _fit{};
	FeedbackWindow _window{};
	Request<vehicle_torque_setpoint_s> _torque{ORB_ID(vehicle_torque_setpoint)};
	Request<vehicle_thrust_setpoint_s> _thrust{ORB_ID(vehicle_thrust_setpoint)};
	uORB::Subscription _motors{ORB_ID(actuator_motors)};
};
}
