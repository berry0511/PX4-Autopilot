#pragma once
#include "QuadRateLoop.hpp"

namespace kty
{
// Single pilot-input path. Only the caller can publish an allocation.
class BenchModes
{
public:
	enum class Mode { Stabilized, Altitude, Position };
	struct Pilot {
		double roll{}, pitch{}, yaw{}, throttle{}; // normalized, centered
	};
	struct Nav {
		double north{}, east{}, vn{}, ve{}, down{}, vd{}, ad{}; // local NED, SI
		bool xy{}, z{};
	};

	void clear() { _started = false; }

	bool step(Mode mode, const Pilot &pilot, const Nav &nav, QuadRateLoop::Sample s, double yaw,
		  QuadRateLoop::Trace &trace, bool board = false)
	{
		const bool z = mode != Mode::Stabilized;
		const bool xy = mode == Mode::Position;
		trace = {};

		if ((z && !nav.z) || (xy && !nav.xy) || mode > Mode::Position ||
		    !(fabs(pilot.roll) <= 1. && fabs(pilot.pitch) <= 1. && fabs(pilot.yaw) <= 1. && fabs(pilot.throttle) <= 1.)) {
			clear();
			return false;
		}

		if (!_started || (!board && mode != _mode)) {
			if (s.airborne || !_loop.reset(true, z, xy, board,
						       board ? QuadAllocation::Spin::X500 : QuadAllocation::Spin::Reference)) {
				clear();
				return false;
			}

			_anchor = nav;
			_moving = _translating = false;
			_started = true;
		} else if (mode != _mode) {
			_loop.assist(z, xy, -100. * nav.down, -100. * nav.vd);
			if (_mode == Mode::Stabilized || !z) {
				_anchor.down = nav.down;
				_moving = false;
			}
			_anchor.north = nav.north;
			_anchor.east = nav.east;
			_translating = false;
		}
		_mode = mode;
		if (board && (!_loop.airborne() && (s.stopped || s.idle))) {
			_anchor = nav;
			_moving = _translating = false;
		}

		QuadRateLoop::AngleTarget t{};
		t.gain_scale = 1.;
		t.yaw = yaw;
		t.yaw_command = fabs(pilot.yaw) > .05 ? AngleTracker::YawCommand::Rate : AngleTracker::YawCommand::Lock;
		t.angles = {pilot.roll * M_PI / 6., pilot.pitch * M_PI / 6., -pilot.yaw * M_PI / 2.};
		t.pre_rp = t.pre_yaw = s.airborne;
		HeightControl::Input height{};
		if (!z) {
			t.throttle = (pilot.throttle + 1.) * 50.;

		} else {
			// Both assisted modes own Z through HeightControl, never direct throttle.
			height.position = -100. * nav.down;
			height.velocity = -100. * nav.vd;
			height.acceleration = -100. * nav.ad;
			height.home = height.goal = -100. * _anchor.down;

			if (fabs(pilot.throttle) > .05) {
				height.command = HeightControl::Command::Velocity;
				height.goal = 100. * pilot.throttle;
				_moving = true;

			} else if (_moving) {
				height.command = HeightControl::Command::Lock;
			}
		}

		HorizontalControl::Input horizontal{};
		horizontal.position = {nav.east * 100., nav.north * 100.};
		horizontal.velocity = {nav.ve * 100., nav.vn * 100.};
		horizontal.goal = {_anchor.east * 100., _anchor.north * 100.};

		if (xy && (fabs(pilot.roll) > .05 || fabs(pilot.pitch) > .05)) {
			// PX4 positive pitch: forward. MAX yaw is measured from East toward North.
			const matrix::Vector2<double> body{pilot.pitch, -pilot.roll};
			horizontal.command = HorizontalControl::Command::Velocity;
			horizontal.goal = matrix::Dcm2<double>(yaw) * body * (100. / fmax(1., body.norm()));
			_translating = true;
		} else if (xy && _translating) {
			horizontal.command = HorizontalControl::Command::Lock;
		}

		if (!_loop.stepAngles(s, t, trace, z ? &height : nullptr, xy ? &horizontal : nullptr)) {
			clear();
			return false;
		}

		return true;
	}

private:
	QuadRateLoop _loop{};
	Nav _anchor{};
	Mode _mode{Mode::Stabilized};
	bool _started{}, _moving{}, _translating{};
};
}
