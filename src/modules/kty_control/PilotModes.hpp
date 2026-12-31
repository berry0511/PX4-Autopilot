#pragma once
#include <lib/kty/Timing.hpp>
#include "DirectLand.hpp"

namespace kty
{
// Single pilot-input path. Only the caller can publish an allocation.
class PilotModes
{
public:
	enum class Guidance { Pilot, Takeoff, Hold, Land, VerticalHold, Descend, Level, InertialDescend, Route, RouteLand, GroundIdle };
	enum class Mode { Stabilized, Altitude, Position };
	struct Pilot {
		double roll{}, pitch{}, yaw{}, throttle{}; // normalized, centered
	};
	// MAX MFunc_NeutralZ = 5 on a 0..100 scale. Match the float RC
	// boundary; remove the band without rescaling the remaining travel.
	static constexpr double neutral = static_cast<double>(.1f);
	static double stick(double value)
	{
		return value > neutral ? value - neutral : (value < -neutral ? value + neutral : 0.);
	}

	static bool idleStick(bool manual, double throttle)
	{
		return manual ? throttle < static_cast<double>(-.8f) : throttle <= neutral;
	}

	// In assisted flight idleStick means "not commanding a climb", not stopped motors.
	static bool mayReadRpm(Mode mode, const QuadRateLoop::Sample &s, bool flying, bool landing_idle)
	{
		return flying && !landing_idle && !s.stopped && !s.late_bin && !s.observer_only
		       && (!s.idle || mode == Mode::Altitude || mode == Mode::Position);
	}

	// Deadband-removed sticks. Use one physical velocity span for both
	// the requested speed and the M32 error in 50-unit stick coordinates.
	static void velocityIntent(HorizontalControl::Input &horizontal, double yaw, double pitch, double roll,
				   double pilot_speed)
	{
		const double velocity_per_unit = pilot_speed / 50.; // same span for demand and measured error
		const matrix::Vector2<double> body{pitch, -roll};
		const matrix::Vector2<double> intent = matrix::Dcm2<double>(yaw) * body * pilot_speed;
		const double error = (intent - horizontal.velocity).norm() / velocity_per_unit;
		horizontal.command = HorizontalControl::Command::Velocity;
		horizontal.pilot_velocity = true;
		horizontal.roll_limit = fmax(.05, fmin(50., error) * atan2(600. / 50., 980.665));
		horizontal.goal = intent / fmax(1., body.norm());
	}

	void setManualSpeed(float manual, float limit)
	{
		speed_cm_s = std::isfinite(manual) && std::isfinite(limit) && manual > 0.f && limit > 0.f
			     ? 100. * fmin(double(manual), double(limit)) : 0.;
	}

	double speed_cm_s{};

	// Update on parameter notification, never from the fast stick path.
	// Retain the previous setting for an invalid axis. Unconfigured standalone
	// callers start with the legacy span until the first parameter snapshot.
	void setPilotRates(float up, float down, float yaw_deg_s)
	{
		if (up >= .5f && up <= 8.f) { _up_cm_s = 100. * double(up); }
		if (down >= .5f && down <= 4.f) { _down_cm_s = 100. * double(down); }
		if (yaw_deg_s >= 0.f && yaw_deg_s <= 400.f) { _yaw_rad_s = double(yaw_deg_s) * (M_PI / 180.); }
	}

	double climbGoal(double throttle) const
	{
		const double climb = stick(throttle);
		return climb * (climb > 0. ? _up_cm_s : _down_cm_s);
	}

	double yawGoal(double yaw) const { return -yaw * _yaw_rad_s; }

	struct Nav {
		double north{}, east{}, vn{}, ve{}, down{}, vd{}, ad{}; // local NED, SI
		bool xy{}, z{};
		matrix::Vector2<double> disturbance{}; // ENU cm/s²
		double motion_enu{}; // map rotation, not measured airframe rotation
		matrix::Vector3f target{}, target_velocity{}, target_acceleration{}; // Navigator path, NED SI
		float target_yaw{NAN};
		double down_speed{}; // commanded NED m/s in LAND or DESCEND
		bool velocity_only{};
		bool continue_descent{};
		uint64_t takeoff_stamp{};
		double takeoff_down{NAN};
		bool takeoff_selected{}; // actual PX4 mode, even while a target is missing
	};

	void recapture(const Nav &nav)
	{
		_anchor_down = nav.down;
		_moving = false;
		_lock_skip = 0;
		_loop.recapture(-100. * nav.down, -100. * nav.vd, {100. * nav.ve, 100. * nav.vn});
	}

	// Apply each PX4 NED reset once, independently of XY. If more than
	// one reset was missed the last delta alone cannot move the trajectory.
	void resetVertical(double down, double vd, bool shift)
	{
		if (!_started || _mode == Mode::Stabilized) { return; }

		if (shift) {
			_anchor_down += down;
		} else {
			_anchor_down = down;
			_landing = false;
			_moving = false;
			_lock_skip = 0;
		}

		_loop.resetVertical(-100. * down, -100. * vd, shift);
		discardCommand();
	}

	// A recovered horizontal datum is not a new IMU or flight epoch.
	// Discard even an automatic landing target in the old XY frame.
	void resetHorizontal()
	{
		if (!_started || _mode != Mode::Position) { return; }
		_loop.assist(true, false, 0., 0., {});
		_mode = Mode::Altitude; // re-seed with the next validated XY velocity
		_landing = false;
		_relock_xy = true;
		discardCommand();
	}

	// Ground climb only, after RC selection and allocation readback on
	// this tick. An XY reset on a prior observer tick grants no authority.
	void missingPilotRamp(bool continuing, double published)
	{
		if (!airborne()) { rejectCandidate(continuing ? published : 0.); }
	}

	bool continuingDescent() const { return _started && _blind_descent; }
	bool airborne() const { return _started && _loop.airborne(); }
	void discardCommand() { _loop.discardCommand(); _allocation_down = NAN; }
	void rejectCandidate(double published) { _loop.rejectCandidate(published); _allocation_down = NAN; }
	void reanchor(double published = 0., bool cache_pause = false) { _loop.reanchor(published, cache_pause); _allocation_down = NAN; }

	void resumeAirborne(double published) { _loop.resumeAirborne(published); _allocation_down = NAN; }

	bool acceptsGroundTarget(uint64_t target) const
	{
		return !_interrupted_at || (target > _interrupted_at && target > _takeoff_stamp);
	}

	// Target identity belongs to the arm epoch, not an estimator
	// reset or reinitialization of the control loop.
	void newArm() { _interrupted_at = _takeoff_stamp = 0; }

	void interruptGroundRamp(uint64_t sample)
	{
		if (_guidance == Guidance::Takeoff && !airborne() && _takeoff_stamp && !_interrupted_at) {
			_interrupted_at = sample > _takeoff_stamp ? sample : _takeoff_stamp;
		}
	}

	template<typename Local>
	void checkGroundHistory(uint64_t sample, const Local &l)
	{
		if (!l.xy_valid || !l.v_xy_valid || !l.z_valid || !l.v_z_valid || !l.z_global) {
			interruptGroundRamp(sample);
		}
	}

	void clear()
	{
		interruptGroundRamp(_takeoff_stamp);
		_blind_descent = _velocity_only = _started = _relock_xy = false;
		_guidance = Guidance::Pilot;
		_landing = false;
		_allocation_down = NAN;
	}

#ifdef KTY_PX4_ALLOCATION
	// A missing reply holds the last published ramp value, not the
	// unbounded demand. This is not a measurement or an ESO update.
	void retainPublishedThrottle(QuadRateLoop::Command &trace, double published)
	{
		trace.throttle = published;
		_loop.retainResolvedCommand(trace);
	}

	void resolveLandingIdle(QuadRateLoop::Command &trace)
	{
		trace.request.zero();
		trace.throttle = 0.;
		_loop.retainResolvedCommand(trace);
	}

#endif

	// NED velocity intent for the completed allocation, not the
	// filtered vertical velocity or the output of the tracker.
	HeightControl::Command heightCommand() const { return _height_command; }
	float allocationDown() const { return _allocation_down; }

	bool step(Mode mode, const Pilot &pilot, const Nav &nav, QuadRateLoop::Sample s, double yaw,
		  QuadRateLoop::Trace &trace, uint64_t position_entry = 0,
		  Guidance guidance = Guidance::Pilot, double height_cm = 0., bool finish_takeoff = false,
		  bool mission_brake = false)
	{
		// Only a bin missing XY from before acquisition belongs to
		// Altitude history. Do not skip a valid, fresh allocation or
		// fall back on a missing XY sample at/after entry.
		if (_started && _mode == Mode::Altitude && mode == Mode::Position
		    && !nav.xy && s.time_us < position_entry) {
			mode = Mode::Altitude;
			guidance = Guidance::Pilot;
			s.observer_only = true;
		}

		const auto previous_xy = trace.horizontal.mode;
		const auto previous_z = trace.height.mode;
		const bool z = mode != Mode::Stabilized;
		const bool xy = mode == Mode::Position;
		trace.reset();

		const bool descending = guidance == Guidance::InertialDescend || guidance == Guidance::Descend;
		if (s.stopped || !descending) { _blind_descent = false; }

		s.continue_descent = continuingDescent() && nav.continue_descent && !s.stopped;
		const bool vertical_active = airborne() || s.continue_descent;

		if (nav.velocity_only && (nav.z || mode != Mode::Altitude || s.stopped || !vertical_active
					  || (guidance != Guidance::Descend && guidance != Guidance::VerticalHold))) {
			return false;
		}

		if ((z && !nav.z && !nav.velocity_only) || (xy && (!nav.xy || !std::isfinite(nav.ve) || !std::isfinite(nav.vn)))
		    || mode > Mode::Position ||
		    !(fabs(pilot.roll) <= 1. && fabs(pilot.pitch) <= 1. && fabs(pilot.yaw) <= 1. && fabs(pilot.throttle) <= 1.)) {
			clear();
			return false;
		}

		if (!_started) {
#ifdef KTY_PX4_ALLOCATION
			_loop.setDynamics(s.dynamics);
			if (s.airborne || !_loop.reset(true, z, xy, true)) {
#else
			if (s.airborne || !_loop.reset(true, z, xy, true,
						       QuadAllocation::Spin::X500)) {
#endif
				clear();
				return false;
			}

			_anchor_down = nav.down;
			_moving = false;
			_started = true;
		} else if (mode != _mode) {
			// A single observation without XY already invalidates LAND's
			// old frame, even if no guidance step is due on that tick.
			if (_mode == Mode::Position && !xy) {
				_landing = false;
				_relock_xy = true;
			}
			// On velocity-only entry from inertial descent, the tracker
			// integrates relative displacement, not a measured height.
			_loop.assist(z, xy, nav.velocity_only ? 0. : -100. * nav.down, -100. * nav.vd,
				     {100. * nav.ve, 100. * nav.vn}, s.continue_descent);
			if (_mode == Mode::Stabilized || !z) {
				_anchor_down = nav.down;
				_moving = false;
			}
		}
		if (_velocity_only && z && nav.z) {
			resetVertical(nav.down, nav.vd, false);
		}

		_velocity_only = nav.velocity_only;
		_mode = mode;
		if (!_loop.airborne() && (s.stopped || s.idle)) {
			_anchor_down = nav.down;
			_moving = false;
		}

		QuadRateLoop::AngleTarget t{};
		t.gain_scale = s.environment;
		t.yaw = yaw;
		t.motion_enu = nav.motion_enu;
		const double pitch = z ? stick(pilot.pitch) : pilot.pitch;
		const double roll = z ? stick(pilot.roll) : pilot.roll;
		t.yaw_command = _yaw_rad_s > 0. && fabs(pilot.yaw) > (z ? neutral : .05) ? AngleTracker::YawCommand::Rate : AngleTracker::YawCommand::Lock;
		t.angles = {roll * M_PI / 6., pitch * M_PI / 6., yawGoal(pilot.yaw)};
		t.pre_rp = t.pre_yaw = s.airborne;
		HeightControl::Input height{};
		// A late bin cannot consume a pilot edge or the first Z lock.
		const bool due = _loop.controlDue() && !s.observer_only && !s.stopped;
		if (!z) {
			t.throttle = (pilot.throttle + 1.) * 50.;

		} else {
			// Both assisted modes own Z through HeightControl, never direct throttle.
			height.velocity_only = nav.velocity_only;
			height.position = nav.velocity_only ? double(NAN) : -100. * nav.down;
			height.velocity = -100. * nav.vd;
			// MAX uses the control acceleration for both the vertical ESO and
			// height error. It is already gravity compensated, up-positive, cm/s^2.
			height.acceleration = s.up_acceleration;
			height.home = height.goal = -100. * _anchor_down;

			const double climb = climbGoal(pilot.throttle);

			if (fabs(climb) > 0.) {
				height.command = HeightControl::Command::Velocity;
				height.goal = climb;
				if (due) {
					_moving = true;
					_lock_skip = 0;
				}

			} else if (_moving && due) {
				// MAX M32 sends ZLock at 50 Hz. Each call re-anchors
				// tracker position, even after braking. Leave the inner
				// controller running between requests; never delay release.
				if (_lock_skip == 0) {
					height.command = HeightControl::Command::Lock;
					_lock_skip = Timing::control_hz / 50 - 1;

				} else {
					height.command = HeightControl::Command::Continue;
					--_lock_skip;
				}
			}
		}

		HorizontalControl::Input horizontal{};
		horizontal.wind = nav.disturbance;
		horizontal.position = {nav.east * 100., nav.north * 100.};
		horizontal.velocity = {nav.ve * 100., nav.vn * 100.};

		if (guidance == Guidance::Pilot && xy && speed_cm_s > 0. && (fabs(pitch) > 0. || fabs(roll) > 0.)) {
			velocityIntent(horizontal, yaw, pitch, roll, speed_cm_s);

		} else if (xy) {
			// MAX XYLock brakes on entry. Once captured, repeated
			// requests leave the horizontal controller's target intact.
			horizontal.command = HorizontalControl::Command::Lock;
		}

		// A queued observation can invalidate a ramp but cannot restart
		// one. Date the first loss by measurement, not scheduler wake.
		const uint64_t observed = s.measurement ? s.measurement : s.time_us;
		const bool lost_target = _guidance == Guidance::Takeoff && guidance == Guidance::Hold && !nav.takeoff_stamp;
		if (nav.takeoff_selected && (guidance == Guidance::VerticalHold || lost_target)
		    && !_loop.airborne() && !s.stopped) {
			if (!_interrupted_at) { _interrupted_at = observed; }

		} else if (due && !nav.takeoff_selected && guidance != Guidance::Takeoff) {
			_interrupted_at = (guidance == Guidance::VerticalHold || guidance == Guidance::Descend) ? observed : 0;
		}

		if (guidance == Guidance::Takeoff && !_loop.airborne() && _interrupted_at) {
			if (!acceptsGroundTarget(nav.takeoff_stamp)) {
				guidance = Guidance::Hold;

			} else if (due) {
				_interrupted_at = 0;
			}
		}

		if (guidance == Guidance::GroundIdle) {
			if (z || _loop.airborne() || s.stopped) { return false; }

			t.angles.zero();
			t.yaw_command = AngleTracker::YawCommand::Lock;
			t.throttle = 0.;
			s.idle = true;

		} else if (guidance == Guidance::Level || guidance == Guidance::InertialDescend) {
			if (z || !vertical_active || s.stopped) { return false; }

			// FlightTaskDescend's no-velocity target is +0.3 m/s² NED.
			// No velocity intent or landing evidence exists on this path.
			t.angles.zero();
			t.yaw_command = AngleTracker::YawCommand::Lock;
			t.inertial = true;
			t.up_target = guidance == Guidance::InertialDescend ? -30. : 0.;
			t.throttle = 0.;
			_moving = _landing = false;

		} else if (guidance == Guidance::VerticalHold || guidance == Guidance::Descend) {
			if (mode != Mode::Altitude) { return false; }

			// No horizontal measurement, no earth-frame target. Keep the
			// existing attitude and Z loops, using the actual vertical state.
			t.angles.zero();
			t.yaw_command = AngleTracker::YawCommand::Lock;
			if (due) {
				_moving = false;
				_landing = false;
			}
			height.command = HeightControl::Command::Velocity;
			height.goal = guidance == Guidance::Descend ? -100. * nav.down_speed : 0.;

		} else if (guidance != Guidance::Pilot) {
			if (!xy) { return false; }

			const bool entering = _guidance == Guidance::Pilot || _guidance == Guidance::VerticalHold
					      || _guidance == Guidance::Descend || _guidance == Guidance::Level
					      || _guidance == Guidance::InertialDescend;
			if (entering) { _yaw_goal = yaw - nav.motion_enu; }

			t.angles = {0., 0., _yaw_goal};
			t.yaw_command = AngleTracker::YawCommand::Lock;
			height.command = HeightControl::Command::Continue;
			horizontal.command = HorizontalControl::Command::Continue;
			if (due) { _moving = false; }

			if ((guidance == Guidance::Hold || guidance == Guidance::Land) && !_loop.airborne()) {
				if (due) { _landing = false; }
				horizontal.command = HorizontalControl::Command::Lock;
				height.command = HeightControl::Command::Velocity;
				height.goal = guidance == Guidance::Land ? -100. * nav.down_speed : 0.;

			} else if (guidance == Guidance::Route || guidance == Guidance::RouteLand) {
				if (!_loop.airborne() || s.stopped || !nav.target.isAllFinite()
				    || !nav.target_velocity.isAllFinite() || !nav.target_acceleration.isAllFinite()) { return false; }

				// Native smoothed setpoints, not an external OFFBOARD owner.
				horizontal.command = HorizontalControl::Command::OffboardPosition;
				horizontal.goal = {100. * double(nav.target(1)), 100. * double(nav.target(0))};
				horizontal.feed_velocity = {100. * double(nav.target_velocity(1)), 100. * double(nav.target_velocity(0))};
				horizontal.feed_acceleration = {100. * double(nav.target_acceleration(1)), 100. * double(nav.target_acceleration(0))};

				if (guidance == Guidance::RouteLand) {
					height.command = HeightControl::Command::Velocity;
					height.goal = -100. * nav.down_speed;

				} else {
					height.command = HeightControl::Command::OffboardPosition;
					height.goal = -100. * double(nav.target(2));
					height.feed_velocity = -100. * double(nav.target_velocity(2));
					height.feed_acceleration = -100. * double(nav.target_acceleration(2));
				}

				if (std::isfinite(nav.target_yaw)) {
					t.angles(2) = M_PI_2 - double(nav.target_yaw);
					t.yaw_reference.airframe = yaw - nav.motion_enu;
					t.yaw_reference.alignment = nav.motion_enu;
					t.yaw_command = AngleTracker::YawCommand::Absolute;
				}

				if (due) { _landing = false; }

			} else if (guidance == Guidance::Land) {
				if (!_landing && !_land.enter(_loop.airborne(), true)) { return false; }
				_landing = true;
				DirectLand::Input in{};
				in.enabled = in.automatic = true;
				// Only a completed LAND update can report that braking
				// settled. TAKEOFF may still be tracking a position in climb.
				in.xy_hold = _guidance == Guidance::Land && !_relock_xy && previous_xy == HorizontalControl::Command::Position;
				in.z_hold = _guidance == Guidance::Land && previous_z == HeightControl::Command::Position;
				in.xy = horizontal.position;
				in.down_speed = nav.down_speed;
				if (due && !_land.guide(in).apply(horizontal, height, t)) { return false; }

			} else if (guidance == Guidance::Takeoff && _loop.airborne() && std::isfinite(nav.takeoff_down)) {
				if (entering || _guidance != Guidance::Takeoff) {
					horizontal.command = HorizontalControl::Command::Lock;
				}

				height.command = HeightControl::Command::Position;
				height.goal = -100. * nav.takeoff_down;

			} else if (guidance == Guidance::Takeoff && !_loop.airborne()
				   && (_guidance != Guidance::Takeoff || nav.takeoff_stamp > _takeoff_stamp)) {
				if (due) { _takeoff_stamp = nav.takeoff_stamp; }

				// Returning from vertical-only guidance is not a new takeoff.
				height.command = HeightControl::Command::Takeoff;
				height.goal = height_cm;

			} else if ((mission_brake && guidance == Guidance::Hold) || _landing || entering || _guidance == Guidance::Land
				   || _guidance == Guidance::Route || _guidance == Guidance::RouteLand
				   || (guidance == Guidance::Hold && _guidance == Guidance::Takeoff && !finish_takeoff)) {
				// Even if XY loss invalidated LAND's target, its last
				// committed vertical descent still needs to be braked.
				horizontal.command = HorizontalControl::Command::Lock;
				height.command = HeightControl::Command::Lock;
				if (due) { _landing = false; }
			}
		} else if (_guidance != Guidance::Pilot) {
			if (due && z && height.command == HeightControl::Command::Position) {
				height.command = HeightControl::Command::Lock;
				_moving = true;
			}
			if (due) { _landing = false; }
		}

		if (due) {
			// A repeated MAX lock normally preserves a captured position.
			// Cancel a Navigator climb through the existing braking branch;
			// natural completion sends Continue, not Lock.
			height.release_position = ((mission_brake && guidance == Guidance::Hold)
						   || (_guidance == Guidance::Takeoff && guidance != Guidance::Takeoff))
						  && height.command == HeightControl::Command::Lock;

			// A new LAND after a go-around must brake and capture again,
			// even if TAKEOFF already had an absolute target on entry.
			if (guidance != Guidance::Land) { _landing = false; }

			if (xy && _relock_xy && horizontal.command == HorizontalControl::Command::Continue) {
				horizontal.command = HorizontalControl::Command::Lock;
			}
			_relock_xy = false;
			_guidance = guidance;
		}

		if (!_loop.stepAngles(s, t, trace, z ? &height : nullptr, xy ? &horizontal : nullptr)) {
			clear();
			return false;
		}

		if (trace.allocation_time == s.time_us) {
			if (guidance == Guidance::InertialDescend && vertical_active) { _blind_descent = true; }

#ifdef KTY_PX4_ALLOCATION
			const bool ramp_cancel = (guidance == Guidance::Hold || guidance == Guidance::Land) && !trace.flight.airborne;
			const bool vertical_ground = (guidance == Guidance::VerticalHold || guidance == Guidance::Descend)
						     && !trace.flight.airborne && !s.continue_descent;
			if (ramp_cancel || vertical_ground) {
				DirectLand::resolveRampCancel(trace);
				_loop.retainResolvedCommand(trace);
			}
#endif
			_allocation_down = NAN;

			if (z && !s.stopped) {
				_height_command = height.command;
				_allocation_down = height.command == HeightControl::Command::Velocity
						   ? static_cast<float>(-.01 * height.goal) : 0.f;
			}
		}

		return true;
	}

private:
	double _up_cm_s{100.}, _down_cm_s{100.}, _yaw_rad_s{M_PI / 2.};
	Guidance _guidance{Guidance::Pilot};
	bool _landing{}, _velocity_only{};
	double _yaw_goal{};
	DirectLand _land{};
	HeightControl::Command _height_command{};
	float _allocation_down{NAN};
	QuadRateLoop _loop{};
	uint64_t _takeoff_stamp{}, _interrupted_at{};
	double _anchor_down{};
	Mode _mode{Mode::Stabilized};
	bool _blind_descent{};
	bool _started{}, _moving{}, _relock_xy{};
	uint8_t _lock_skip{};
};
}
