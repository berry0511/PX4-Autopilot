#pragma once

#include <lib/kty/Timing.hpp>
#include <stdint.h>
#include "HeightControl.hpp"
#include "FlightState.hpp"
#include "HorizontalControl.hpp"
#ifndef KTY_PX4_ALLOCATION
#include "test/QuadAllocation.hpp"
#endif
#include "RateObserver.hpp"
#include "VerticalObserver.hpp"

namespace kty
{
// Shared observer and control loop. Inputs are in the MAX reference domain.
class QuadRateLoop
{
public:
	// Diagonal FLU acceleration per internal differential unit at unit
	// thrust slope. Scale the forward and inverse paths together.
	struct Dynamics {
		matrix::Vector3d gain{5.5, 5.5, 1.};
		double tau{.07f}, idle{}, quadratic{}, inverse{};
		bool physical{};

		// Internal differential units are positive on all axes (including yaw).
		// Reject invalid divisors; do not clamp or partially apply a profile.
		bool setReference(float roll, float pitch, float yaw)
		{
			const auto valid = [](float b) { return b >= .1f && b <= 100.f; };

			if (physical || !valid(roll) || !valid(pitch) || !valid(yaw)) { return false; }

			gain = matrix::Vector3d{roll, pitch, yaw};
			return true;
		}

		// Principal moments of a real body satisfy all three triangle
		// inequalities. Do not infer inertia from arm spacing or mass.
		static bool validInertia(double x, double y, double z)
		{
			return x > 0. && y > 0. && z > 0. && std::isfinite(x + y + z)
			       && x <= (y + z) * 1.000001 && y <= (x + z) * 1.000001 && z <= (x + y) * 1.000001;
		}

		// Differentiate the plant after FunctionMotors' inverse curve
		// and the driver's minimum-to-maximum affine map.
		double slope(double collective) const
		{
			if (!physical) { return 1.; }

			const double b = 1. - inverse;
			const double derivative = sqrt(b * b + 4. * inverse * collective);
			const double drive = 2. * collective / (b + derivative);
			const double motor = idle + (1. - idle) * drive;
			return (1. - idle) * (1. - quadratic + 2. * quadratic * motor) / derivative;
		}
	};

	// Identify only the incremental response relative to the airframe model.
	// Fit differences over 20 ms against integrated allocated authority;
	// a free intercept removes steady load. No injected excitation.
	struct Response {
		double power{}, integral{}, duration{}, start{}, sx{}, sy{}, xx{}, xy{}, yy{};
		double ratio{1.}, target{1.};
		unsigned tick{}, count{};

		void freeze()
		{
			const double last = ratio;
			*this = {};
			ratio = target = last;
		}

		void observe(double gyro, double drive, double alpha, double dt = 1. / Timing::control_hz)
		{
			constexpr unsigned block = Timing::control_hz / 50;
			if (!std::isfinite(gyro) || !std::isfinite(drive)
			    || !(dt > 0. && std::isfinite(dt)) || !(alpha > 0. && alpha <= 1.)) {
				freeze();
				return;
			}

			ratio += dt * (target - ratio);
			power += alpha * (drive - power);
			if (tick++ < block) {
				start = gyro;
				return;
			}

			integral += power * dt;
			duration += dt;
			if (tick < 2 * block) { return; }

			// A constant drive and disturbance must not look correlated
			// merely because the gyro intervals vary. Express both
			// increments per nominal 20 ms for the excitation threshold.
			const double scale = .02 / duration;
			const double input = integral * scale;
			const double change = (gyro - start) * scale;
			sx += input;
			sy += change;
			xx += input * input;
			xy += input * change;
			yy += change * change;
			duration = integral = 0.;
			start = gyro;
			tick = block;
			if (++count < 25) { return; }

			const double a = xx - sx * sx / count;
			const double b = yy - sy * sy / count;
			const double c = xy - sx * sy / count;

			// Reject weak (< .002 rad/s rms per block), incoherent or
			// implausible fits. Limit the correction, not the pilot input.
			if (a > count * 4.e-6 && b > 0. && c > 0. && c * c > .9 * a * b
			    && c > .5 * a && c < 2. * a) {
				target = fmin(1.5, fmax(.67, c / a));
			} else {
				target = ratio;
			}

			count = 0;
			sx = sy = xx = xy = yy = 0.;
		}
	};

	struct Applied {
		matrix::Vector3d realized{};
		double collective{};
		uint64_t sample{};
		uint64_t previous{}; // preceding successfully published model step
		uint64_t completed{}; // actual allocator publication, not an ESC measurement
		double scale{};
		matrix::Vector3d response{1., 1., 1.};
		bool interior{}, missing{};
		double environment{1.};
	};

	struct Sample {
		Applied applied{};
		const Applied *learning{}; // valid only for this step; never drives prediction
		Dynamics dynamics{};
		float rpm_tau{}; // fresh seconds for this tick only; zero revokes
		bool geometry_changed{};
		uint64_t time_us{}; // periodic model tick
		uint64_t accel_end{};
		uint64_t measurement{}; // real gyro endpoint; zero in synchronous unit models
		matrix::Vector3d gyro{};
		matrix::Quatd tilt{}; // yaw removed, forward rotation for acceleration filtering
		double up_acceleration{}, cosine{};
		bool airborne{};
		bool continue_descent{}; // vertical command only, never evidence of flight
		bool free_flight{}; // fresh platform contact report; learning only
		bool idle{}; // equal motor minimum, no attitude torque
		bool observer_only{}; // catch-up bin; keep previously applied command
		bool late_bin{}; // wait for a fresh bin instead of losing a whole control period
		double environment{1.};
		bool environment_unsettled{};
		bool stopped{}; // actual output inhibited; do not feed fictitious thrust to ESO
	};

	struct Target {
		matrix::Vector3d rate{}, acceleration{}, jerk{}; // post-tracker body rate branch
		double throttle{}, gain_scale{};
		bool pre_rp{}, pre_yaw{};
	};

	struct AngleTarget {
		matrix::Vector3d angles{}; // tilt vector; z is a yaw command (rad), rate (rad/s) or ignored by Lock/Continue
		double yaw{}, throttle{}, gain_scale{};
		double motion_enu{};
		AngleTracker::YawReference yaw_reference{};
		AngleTracker::YawCommand yaw_command{AngleTracker::YawCommand::Angle};
		bool pre_rp{}, pre_yaw{};
		bool inertial{};
		double up_target{}; // cm/s², only when no vertical reference is available
	};

	// One demand, even when an observer tick ends the batch.
	struct Command {
		matrix::Vector3d request{};
		double throttle{};
		uint64_t allocation_time{};
		double scale{1.};
		matrix::Vector3d response{1., 1., 1.};
		double environment{1.};
		double hover{}; // vertical estimate at the time of the allocation
	};

	struct Trace : Command {
		void reset()
		{
			// Keep a full default Trace off the INS2 stack.
			static const Trace empty{};
			*this = empty;
		}

		FlightState::Flags flight{};
		double prediction_tau{};
		matrix::Vector3d effectiveness{};
		HorizontalControl::Output horizontal{};
		matrix::Vector2<double> tilt_goal{}; // tracker input; diagnostics only
		HeightControl::Output height{};
		AngleTracker::Output tracking{};
		RateObserver::Estimate axes[3]{};
		double notch_hz[3][2]{}; // tracked centers; high bands may be bypassed
		VerticalObserver::Estimate vertical{};
		double predicted_drive{}, vertical_cosine{};
		bool drive_known{}, causal_drive{}, drive_missing{};
		matrix::Vector3d filtered_acceleration{};
#ifdef KTY_PX4_ALLOCATION
		Applied allocation{};
#else
		QuadAllocation allocation{};
#endif
	};

#ifdef KTY_PX4_ALLOCATION
	bool reset(bool angle_mode = false, bool height_mode = false, bool horizontal_mode = false, bool detect = false)
#else
	bool reset(bool angle_mode = false, bool height_mode = false, bool horizontal_mode = false, bool detect = false,
		   QuadAllocation::Spin spin = QuadAllocation::Spin::Reference)
#endif
	{
		for (auto &spectrum : _spectra) {
			spectrum.reset();
		}

#ifndef KTY_PX4_ALLOCATION
		_spin = spin;
#endif
		_detect = detect;
		_flight = {};
		_horizontal = {};
		_horizontal_output = {};
		_horizontal_mode = horizontal_mode;
		_height = {};
		_height_output = {};
		_height_mode = height_mode;
		_tracker = {};
		_tracking = {};
		_held = {};
		_previous.zero();
		_delay.zero();
		_filtered.zero();
		_command = {};
		_last_accel = _drive_completion = 0;
		_last = 0;
		_scale = _model.slope(.5);
		_operating_point = .5;
		_fit_sample = _fit_gyro = 0;
#ifdef KTY_PX4_ALLOCATION
		_last_learned = 0;
		_pending_fit = {};
#endif
		for (auto &fit : _response) { fit = {}; }
		_hover = 0.;
		_phase = 0;
		_angle_mode = angle_mode;
		RateObserver::Profile roll{}, pitch{}, yaw = RateObserver::Profile::yaw(Timing::observer_hz);
		roll.lag = pitch.lag = yaw.lag = _model.tau;
		roll.effectiveness = _model.gain(0);
		pitch.effectiveness = _model.gain(1);
		yaw.effectiveness = _model.gain(2);
		_ready = (!detect || angle_mode) && ((!height_mode && !horizontal_mode) || angle_mode)
			 && _vertical.reset(Timing::observer_hz, 0., _model.tau) && _axes[0].reset(roll) && _axes[1].reset(pitch)
			 && _axes[2].reset(yaw);
		return _ready;
	}

#ifdef KTY_PX4_ALLOCATION
	void setDynamics(const Dynamics &model) { _model = model; }

	// A cancellation resolved after flight detection must survive the
	// next observer tick, without changing the applied motor feedback.
	void retainResolvedCommand(const Command &resolved) { _command = resolved; }
#endif

	// Do not step the observers through a gap or reuse an old command.
	// The next complete bin re-establishes the fixed-rate time base.
	void discardCommand()
	{
		_command = {};
		_held = {};
		freezeFit();
	}

	// A rejected candidate was never applied. The next missing-feedback
	// step may hold only the last published scalar; never its timestamp.
	void rejectCandidate(double published)
	{
		discardCommand();
		_command.throttle = published;
	}

	void reanchor(double published = 0., bool cache_pause = false)
	{
		_last = 0;
		_drive_completion = 0;
		if (!cache_pause) {
			_phase = 0;
			discardCommand();
		} else {
			// No new gyro available for a scheduled read. Preserve divider and
			// fit only provisionally: require adjacent real replies on resume.
			_command = {};
			_held = {};
		}
		_command.throttle = published;
	}

	// The consumer was absent longer than a full control period.
	// Start one normal allocation on the first valid pair, never catch up.
	void resumeAirborne(double published)
	{
		reanchor(published);
		_phase = Timing::control_divisor - 1;
	}

	void resetVertical(double up, double speed, bool shift)
	{
		if (!_height_mode) { return; }

		if (shift) {
			_height.shift(up, speed);
		} else {
			_height.capture(up, speed);
		}
		_height_output = {};
	}

	void recapture(double up, double speed, const matrix::Vector2<double> &velocity)
	{
		_tracker = {};
		_tracking = {};
		if (_height_mode) { _height.capture(up, speed); }
		if (_horizontal_mode) {
			_horizontal = {};
			_horizontal.seedVelocity(velocity);
			_horizontal_output = {};
		}
	}

	// The pilot changes outer loops, not the IMU epoch.
	bool airborne() const { return _flight.flags().airborne; }
	bool controlDue() const { return _phase + 1 == Timing::control_divisor; }

	void assist(bool height, bool horizontal, double up, double speed, const matrix::Vector2<double> &velocity_xy,
		    bool continue_descent = false)
	{
		if (_height_mode != height) {
			_height = {};
			_height_output = {};
			if (height && (airborne() || continue_descent)) { _height.capture(up, speed); }
			_height_mode = height;
		}
		if (_horizontal_mode != horizontal) {
			_horizontal = {};
			if (horizontal) {
				_horizontal.seedVelocity(velocity_xy);
			}
			_horizontal_output = {};
			_horizontal_mode = horizontal;
		}
	}

	bool step(const Sample &s, const Target &target, Trace &out)
	{
		return advance(s, target, nullptr, out);
	}

	double yawTrackError() const { return _ready && _angle_mode && _command.allocation_time ? _tracker.yawTrackError() : static_cast<double>(NAN); }

	bool stepAngles(const Sample &s, const AngleTarget &angles, Trace &out, const HeightControl::Input *height = nullptr,
			 const HorizontalControl::Input *horizontal = nullptr)
	{
		Target target{};
		target.throttle = angles.throttle;
		target.gain_scale = angles.gain_scale;
		target.pre_rp = angles.pre_rp;
		target.pre_yaw = angles.pre_yaw;
		return advance(s, target, &angles, out, height, horizontal);
	}

private:
	void freezeFit()
	{
		_fit_sample = _fit_gyro = 0;
#ifdef KTY_PX4_ALLOCATION
		_pending_fit = {};
#endif
		for (auto &fit : _response) { fit.freeze(); }
	}

	bool advance(const Sample &s, Target target, const AngleTarget *angles, Trace &out, const HeightControl::Input *height = nullptr,
			 const HorizontalControl::Input *horizontal = nullptr)
	{
		out.reset();

		if (_horizontal_mode != (horizontal != nullptr) || (horizontal && !horizontal->valid())
		    || _height_mode != (height != nullptr) || (height && !height->valid())
		    || _angle_mode != (angles != nullptr)
		    || (angles && (!angles->yaw_reference.valid(angles->yaw_command)
				    || !angles->angles.isAllFinite() || !std::isfinite(angles->yaw) || !std::isfinite(angles->motion_enu)))) {
			return invalidate();
		}

		if (!_ready || !s.time_us || (_last && (s.time_us <= _last || s.time_us - _last != Timing::period_us))
		    || !(s.cosine > 0. && s.cosine <= 1.) || !s.tilt.isAllFinite()
		    || fabs(s.tilt.norm_squared() - 1.) > 1.e-6 || !target.rate.isAllFinite()
		    || !target.acceleration.isAllFinite() || !target.jerk.isAllFinite()
		    || !(target.throttle >= 0. && std::isfinite(target.throttle))
		    || !(target.gain_scale > 0. && std::isfinite(target.gain_scale))) {
			return invalidate();
		}

#ifdef KTY_PX4_ALLOCATION
		if (s.geometry_changed) {
			// Do not correlate a drive on the old matrix with a measurement
			// on the new one. Keep flight detection and all navigation loops.
			freezeFit();
			_drive_completion = 0;
			_model = s.dynamics;

			for (int i = 0; i < 3; ++i) {
				_response[i] = {};
				_axes[i].setEffectiveness(_model.gain(i));
			}
		}

		_held = s.applied;
		const bool missing = _held.missing && !s.stopped;
#else
		const bool missing = false;
#endif
		const bool ground_idle = s.idle && !_flight.flags().airborne;

		if (s.stopped || ground_idle) {
			_flight = {};
		}

		if (s.stopped) {
			_held = {};
			_command = {};
		}

		const bool airborne = _detect ? _flight.flags().airborne : s.airborne;

		if (_detect) {
			target.pre_rp = _flight.flags().pre_rp;
			target.pre_yaw = _flight.flags().pre_yaw;
		}

		Trace &frame = out;
		matrix::Vector3d acceleration{};

		for (int i = 0; i < 3; ++i) {
			if (!_axes[i].correctAdaptive(s.gyro(i), airborne, frame.axes[i], _spectra[i], _basis)) {
				return invalidate();
			}

			for (unsigned j = 0; j < 2; ++j) {
				frame.notch_hz[i][j] = _spectra[i].band(j).center;
			}

			acceleration(i) = frame.axes[i].acceleration;
		}

		// Correct the gain only against the drive predicted on the PREVIOUS
		// tick. Current actuator feedback is consumed by phase two below.
		const bool new_accel = s.accel_end > _last_accel;
		const bool causal_drive = new_accel && _drive_completion && _drive_completion < s.accel_end;
		if (new_accel) { _last_accel = s.accel_end; }
		if (!_vertical.correct(s.up_acceleration, frame.vertical, !missing && (!s.measurement || causal_drive))) {
			return invalidate();
		}

		// Schedule around the measured hover point, not instantaneous
		// stick or requested power. No learning on the ground, in a gap,
		// on a clipped/old allocation or outside the vertical ESO domain.
#ifdef KTY_PX4_ALLOCATION
		constexpr uint64_t control_period = Timing::period_us * Timing::control_divisor;
		const auto gyro_time = s.measurement ? s.measurement : s.time_us;
		// Both profiles estimate a residual in the allocated command domain.
		// Only a physical model needs the thrust derivative; reference b
		// already describes the compensated drive (unit slope).
		const bool can_learn = airborne && s.free_flight && !s.stopped && !s.environment_unsettled
				       && s.cosine > .9 && frame.vertical.hover > 10. && frame.vertical.hover < 95.;
		const auto &reply = s.learning ? *s.learning : _held;
		const bool receipt = (s.learning || !missing) && reply.interior && reply.collective > 0. && reply.collective <= 100.
				     && reply.sample && s.time_us > reply.sample
				     && s.time_us - reply.sample <= 2 * control_period
				     && (!s.measurement || reply.completed);
		if (!can_learn || ((s.learning || !missing) && !receipt)) {
			freezeFit();
		} else {
			// A real reply can precede the first gyro measurement reflecting it.
			// Retain one bounded learning pair only. This is NOT a drive prediction.
			if (_pending_fit.sample && s.time_us - _pending_fit.sample > 2 * control_period) { freezeFit(); }
			if (!_pending_fit.sample && receipt && reply.sample > _last_learned) { _pending_fit = reply; }
			if (_pending_fit.sample && gyro_time > _fit_gyro
			    && (!s.measurement || _pending_fit.completed < gyro_time)) {
				const Applied data = _pending_fit;
				_pending_fit = {};
				// A skipped timer slot isn't a dropped allocation. A missing
				// reply, reversed ID or excessive elapsed time breaks the fit.
				const bool adjacent = s.measurement ? data.previous == _fit_sample :
						      data.sample == _fit_sample + control_period;
				if (!adjacent || data.sample <= _fit_sample ||
				    (_fit_gyro && gyro_time - _fit_gyro > 3 * control_period)) { freezeFit(); }
				const double dt = _fit_gyro ? double(gyro_time - _fit_gyro) * 1.e-6 : Timing::control_dt;
				_last_learned = data.sample;
				_fit_sample = data.sample;
				_fit_gyro = gyro_time;
				if (_model.physical) {
					_operating_point += dt * (frame.vertical.hover * .01 - _operating_point);
				}

				// Only learn the residual. Do not learn a voltage change twice
				// or use the environment of a later observer tick.
				const double slope = data.environment * _model.slope(data.collective * .01);
				// Response fitting and inverse dynamics retain the configured model.
				const double alpha = -expm1(-dt / _model.tau);
				for (int i = 0; i < 3; ++i) {
					_response[i].observe(s.gyro(i), data.realized(i) * _model.gain(i) * slope, alpha, dt);
				}
			}
			if (receipt && reply.sample > _last_learned && !_pending_fit.sample) { _pending_fit = reply; }
			if (!receipt && missing && _fit_sample && s.time_us - _fit_sample >= 3 * control_period + Timing::period_us) {
				freezeFit();
			}
		}

#endif
		_scale = target.gain_scale * _model.slope(_operating_point);
		const matrix::Vector3d ratio{_response[0].ratio, _response[1].ratio, _response[2].ratio};
		Dynamics effective = _model;
		effective.gain = _model.gain.emult(ratio);
		frame.effectiveness = effective.gain * _scale;

		// A late control slot advances the observers only. Do not run the
		// ramp, latch a new request or catch up by two steps on recovery.
		if (controlDue() && (!s.observer_only || s.stopped)) {
			if (horizontal && !_horizontal.advance(*horizontal, airborne, angles->yaw, _tracker.yawRate(),
							      _horizontal_output, _tracker.remainingTilt())) {
				return invalidate();
			}

			if (height) {
				const double previous = missing ? _command.throttle : _held.collective;

				if (!_height.advance(*height, frame.vertical, s.cosine, airborne || s.continue_descent, previous, _model.tau, _height_output, !missing)) {
					return invalidate();
				}

				target.throttle = _height_output.throttle;

			} else if (angles && angles->inertial) {
				if ((!airborne && !s.continue_descent) || s.stopped || horizontal || !(angles->up_target >= -30. && angles->up_target <= 0.)) {
					return invalidate();
				}

				// Same live vertical ESO and calibration as HeightControl.
				// This is force feedforward, not a descent-rate guarantee.
				const double force = frame.vertical.hover + angles->up_target / frame.vertical.gain;
				target.throttle = fmin(100., force / fmax(.3, s.cosine));
			}

			// Before tracker advance: use its previous acceleration in the tilt frame.
			const auto error = _previous - s.tilt.rotateVector(acceleration);
			_delay += (error - _delay) * (8. * 2. * M_PI * Timing::control_dt);
			const matrix::Vector3d level_acc = _previous - _delay;
			_filtered = s.tilt.rotateVectorInverse(level_acc);

			if (angles) {
				const matrix::Vector3d rate{frame.axes[0].rate, frame.axes[1].rate, frame.axes[2].rate};

				auto goal = angles->angles;

				if (horizontal) {
					goal(0) = _horizontal_output.tilt(0);
					goal(1) = _horizontal_output.tilt(1);
				}

				frame.tilt_goal = {goal(0), goal(1)};
				if (!_tracker.advance(goal, angles->yaw - angles->motion_enu, airborne, s.tilt, s.tilt.rotateVector(rate),
						      level_acc, _tracking, angles->yaw_command, &angles->yaw_reference)) {
					return invalidate();
				}

				target.rate = _tracking.rate;
				target.acceleration = _tracking.acceleration;
				target.jerk = _tracking.jerk;
				_previous = _tracking.tracker_acceleration;

			} else {
				_previous = target.acceleration;
			}

			if (!s.observer_only && !s.stopped) {
				auto request = demand(target, frame.axes, _filtered, _scale, effective);

#ifdef KTY_PX4_ALLOCATION
				if (ground_idle) { request.zero(); }
				if (!request.isAllFinite() || !std::isfinite(target.throttle)) { return invalidate(); }
#else
				if (!QuadAllocation::solve(target.throttle, _hover, request, _held, _spin)) {
					return invalidate();
				}

#endif
				_command = {request, ground_idle ? 0. : fmin(100., target.throttle), s.time_us, _scale, ratio, target.gain_scale, frame.vertical.hover};
			}

			if (s.stopped || (ground_idle && !s.observer_only)) {
				_held = {};

#ifndef KTY_PX4_ALLOCATION
				if (ground_idle && !s.stopped) {
					for (double &r : _held.rotor) { r = 10.; }
				}

#endif
			} else if (_detect && !s.observer_only && !missing) {
				const matrix::Vector3d rates{frame.axes[0].rate, frame.axes[1].rate, frame.axes[2].rate};

				if (!_flight.update(_held.collective, frame.vertical.hover, height ? height->acceleration : s.up_acceleration, s.cosine,
						    rates(0), rates(1), rates(2), _tracking.angle_error, (target.rate - rates).norm())) {
					return invalidate();
				}
			}

			_hover = frame.vertical.hover;
		}

		// Choose once for R/P/Y/Z. No last-good hold, even during braking.
		constexpr double dt_prediction = 1. / Timing::observer_hz;
		// The caller filters stabilized low stick. Recheck flight after touchdown detection.
		const bool use_rpm = airborne && (!_detect || _flight.flags().airborne)
				     && !s.stopped && !s.late_bin && !s.observer_only && !missing
				     && s.rpm_tau >= .8f * float(_model.tau) && double(s.rpm_tau) < _model.tau
				     && double(s.rpm_tau) >= dt_prediction;
		frame.prediction_tau = use_rpm ? double(s.rpm_tau) : _model.tau;
		const double alpha_prediction = dt_prediction * (1. / frame.prediction_tau);
		for (auto &axis : _axes) { axis.setPredictionAlpha(alpha_prediction); }
		_vertical.setPredictionAlpha(alpha_prediction);

		matrix::Vector3d applied_scale = ratio * _scale;
#ifdef KTY_PX4_ALLOCATION
		if (_held.scale > 0.) { applied_scale = _held.response * _held.scale; }
#endif

		for (int i = 0; i < 3; ++i) {
			if (!_axes[i].feedback(_held.realized(i), applied_scale(i), !missing)) {
				return invalidate();
			}
		}

#ifdef KTY_PX4_ALLOCATION
		_drive_completion = missing ? 0 : _held.completed;
#endif
		frame.predicted_drive = _vertical.predictedDrive();
		frame.drive_known = _vertical.driveKnown();
		frame.drive_missing = missing;
		frame.causal_drive = causal_drive;
		frame.vertical_cosine = s.cosine;

		if (!_vertical.feedback(_held.collective, s.cosine, !missing, s.stopped)) {
			return invalidate();
		}

		frame.flight = _flight.flags();
		frame.horizontal = _horizontal_output;
		frame.height = _height_output;
		frame.tracking = _tracking;
		frame.allocation = _held;
		static_cast<Command &>(frame) = _command;
		frame.filtered_acceleration = _filtered;
		// A missed deadline never banks work: at most one step on the
		// next fresh bin, followed by a full control interval.
		if (!(s.late_bin && s.observer_only && !s.stopped && controlDue())) {
			_phase = (_phase + 1) % Timing::control_divisor;
		}
		_last = s.time_us;
		return true;
	}

public:
	static matrix::Vector3d demand(const Target &t, const RateObserver::Estimate (&axes)[3],
				     const matrix::Vector3d &acc, double scale, const Dynamics &model)
	{
		matrix::Vector3d u{};

		for (int i = 0; i < 2; ++i) {
			const double desired = 10. * (t.rate(i) - axes[i].rate) + t.acceleration(i);
			const double slope = 10. * (t.acceleration(i) - acc(i)) + t.jerk(i);
			const double change = 36. * (desired - acc(i)) + slope;
			const double active = acc(i) - axes[i].filtered + model.tau * change;
			u(i) = (t.pre_rp ? active : 10. * t.rate(i)) / (model.gain(i) * scale);
		}

		const double yaw = 5. * (t.rate(2) - axes[2].rate) + t.acceleration(2);
		u(2) = (t.pre_yaw ? yaw - axes[2].filtered : t.rate(2)) / (model.gain(2) * scale);
		return u;
	}

private:
	bool invalidate()
	{
		// No further outputs until reset reinitializes every observer and held value.
		_ready = false;
		return false;
	}

#ifndef KTY_PX4_ALLOCATION
	QuadAllocation::Spin _spin{};
#endif
	FlightState _flight{};
	bool _detect{};
	HorizontalControl _horizontal{};
	HorizontalControl::Output _horizontal_output{};
	bool _horizontal_mode{};
	HeightControl _height{};
	HeightControl::Output _height_output{};
	bool _height_mode{};
	AngleTracker _tracker{};
	AngleTracker::Output _tracking{};
	Response _response[3]{};
	uint64_t _fit_sample{}, _fit_gyro{}, _last_accel{}, _drive_completion{};
	Dynamics _model{};
	double _operating_point{.5};
	bool _angle_mode{};
	RateSpectrum::Basis _basis{};
	RateSpectrum _spectra[3]{};
	RateObserver _axes[3]{};
	VerticalObserver _vertical{};
#ifdef KTY_PX4_ALLOCATION
	// A short fit freeze discards history, not the consumed watermark.
	uint64_t _last_learned{};
	Applied _held{}, _pending_fit{};
#else
	QuadAllocation _held{};
#endif
	matrix::Vector3d _previous{}, _delay{}, _filtered{};
	Command _command{};
	uint64_t _last{};
	double _scale{1.}, _hover{};
	unsigned _phase{};
	bool _ready{};
};
}
