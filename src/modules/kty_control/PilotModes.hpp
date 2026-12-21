#pragma once
#include <lib/kty/Timing.hpp>
#include "QuadRateLoop.hpp"

namespace kty
{
// Single pilot-input path. Only the caller can publish an allocation.
class PilotModes
{
public:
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

	struct Nav {
		double north{}, east{}, vn{}, ve{}, down{}, vd{}, ad{}; // local NED, SI
		bool xy{}, z{};
	};

	void clear() { _started = false; _allocation_down = NAN; }

	// Manual NED velocity intent for the completed allocation, not the
	// filtered vertical velocity or the output of the tracker.
	float allocationDown() const { return _allocation_down; }

	bool step(Mode mode, const Pilot &pilot, const Nav &nav, QuadRateLoop::Sample s, double yaw,
		  QuadRateLoop::Trace &trace, bool board = false, uint64_t position_entry = 0)
	{
		// Only a bin missing XY from before acquisition belongs to
		// Altitude history. Do not skip a valid, fresh allocation or
		// fall back on a missing XY sample at/after entry.
		if (board && _started && _mode == Mode::Altitude && mode == Mode::Position
		    && !nav.xy && s.time_us < position_entry) {
			mode = Mode::Altitude;
			s.observer_only = true;
		}

		const bool z = mode != Mode::Stabilized;
		const bool xy = mode == Mode::Position;
		trace = {};

		if ((z && !nav.z) || (xy && (!nav.xy || !std::isfinite(nav.ve) || !std::isfinite(nav.vn)))
		    || mode > Mode::Position ||
		    !(fabs(pilot.roll) <= 1. && fabs(pilot.pitch) <= 1. && fabs(pilot.yaw) <= 1. && fabs(pilot.throttle) <= 1.)) {
			clear();
			return false;
		}

		if (!_started || (!board && mode != _mode)) {
#ifdef KTY_PX4_ALLOCATION
			if (s.airborne || !_loop.reset(true, z, xy, board)) {
#else
			if (s.airborne || !_loop.reset(true, z, xy, board,
						       board ? QuadAllocation::Spin::X500 : QuadAllocation::Spin::Reference)) {
#endif
				clear();
				return false;
			}

			_anchor_down = nav.down;
			_moving = false;
			_started = true;
		} else if (mode != _mode) {
			_loop.assist(z, xy, -100. * nav.down, -100. * nav.vd,
				     {100. * nav.ve, 100. * nav.vn});
			if (_mode == Mode::Stabilized || !z) {
				_anchor_down = nav.down;
				_moving = false;
			}
		}
		_mode = mode;
		if (board && (!_loop.airborne() && (s.stopped || s.idle))) {
			_anchor_down = nav.down;
			_moving = false;
		}

		QuadRateLoop::AngleTarget t{};
		t.gain_scale = 1.;
		t.yaw = yaw;
		const double pitch = z ? stick(pilot.pitch) : pilot.pitch;
		const double roll = z ? stick(pilot.roll) : pilot.roll;
		t.yaw_command = fabs(pilot.yaw) > (z ? neutral : .05) ? AngleTracker::YawCommand::Rate : AngleTracker::YawCommand::Lock;
		t.angles = {roll * M_PI / 6., pitch * M_PI / 6., -pilot.yaw * M_PI / 2.};
		t.pre_rp = t.pre_yaw = s.airborne;
		HeightControl::Input height{};
		if (!z) {
			t.throttle = (pilot.throttle + 1.) * 50.;

		} else {
			// Both assisted modes own Z through HeightControl, never direct throttle.
			height.position = -100. * nav.down;
			height.velocity = -100. * nav.vd;
			height.acceleration = -100. * nav.ad;
			height.home = height.goal = -100. * _anchor_down;

			const double climb = stick(pilot.throttle);

			if (fabs(climb) > 0.) {
				height.command = HeightControl::Command::Velocity;
				height.goal = 100. * climb;
				if (_loop.controlDue()) {
					_moving = true;
					_lock_skip = 0;
				}

			} else if (_moving && _loop.controlDue()) {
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
		horizontal.position = {nav.east * 100., nav.north * 100.};
		horizontal.velocity = {nav.ve * 100., nav.vn * 100.};

		if (xy && (fabs(pitch) > 0. || fabs(roll) > 0.)) {
			// PX4 positive pitch: forward. MAX yaw is measured from East toward North.
			const matrix::Vector2<double> body{pitch, -roll};
			horizontal.command = HorizontalControl::Command::Velocity;
			horizontal.goal = matrix::Dcm2<double>(yaw) * body * (100. / fmax(1., body.norm()));

		} else if (xy) {
			// MAX XYLock brakes on entry. Once captured, repeated
			// requests leave the horizontal controller's target intact.
			horizontal.command = HorizontalControl::Command::Lock;
		}

		if (!_loop.stepAngles(s, t, trace, z ? &height : nullptr, xy ? &horizontal : nullptr)) {
			clear();
			return false;
		}

		if (trace.allocation_time == s.time_us) {
			_allocation_down = NAN;

			if (z && !s.stopped) {
				_allocation_down = height.command == HeightControl::Command::Velocity
						   ? static_cast<float>(-.01 * height.goal) : 0.f;
			}
		}

		return true;
	}

private:
	float _allocation_down{NAN};
	QuadRateLoop _loop{};
	double _anchor_down{};
	Mode _mode{Mode::Stabilized};
	bool _started{}, _moving{};
	uint8_t _lock_skip{};
};
}
