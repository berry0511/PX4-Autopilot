#pragma once
#include "QuadRateLoop.hpp"

namespace kty
{
// Pilot-input replay. Computes internal MAX 4X demand, never output channels.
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

		if (!_started || mode != _mode) {
			if (s.airborne || !_loop.reset(true, z, xy, board && !z,
						       board ? QuadAllocation::Spin::X500 : QuadAllocation::Spin::Reference)) {
				clear();
				return false;
			}

			_anchor = nav;
			_moving = false;
			_mode = mode;
			_started = true;
		}

		QuadRateLoop::AngleTarget t{};
		t.gain_scale = 1.;
		t.yaw = yaw;
		t.yaw_command = fabs(pilot.yaw) > .05 ? AngleTracker::YawCommand::Rate : AngleTracker::YawCommand::Lock;
		t.angles = {pilot.roll * M_PI / 6., pilot.pitch * M_PI / 6., -pilot.yaw * M_PI / 2.};
		t.throttle = (pilot.throttle + 1.) * 50.;
		t.pre_rp = t.pre_yaw = s.airborne;
		HeightControl::Input height{};
		height.position = -100. * nav.down;
		height.velocity = -100. * nav.vd;
		height.acceleration = -100. * nav.ad;
		height.home = height.goal = -100. * _anchor.down;

		if (z && fabs(pilot.throttle) > .05) {
			height.command = HeightControl::Command::Velocity;
			height.goal = 100. * pilot.throttle;
			_moving = true;

		} else if (z && _moving) {
			height.command = HeightControl::Command::Lock;
		}

		HorizontalControl::Input horizontal{};
		horizontal.position = {nav.east * 100., nav.north * 100.};
		horizontal.velocity = {nav.ve * 100., nav.vn * 100.};
		horizontal.goal = {_anchor.east * 100., _anchor.north * 100.};

		// This fixture exercises hold only, not pilot translation.
		if ((xy && (fabs(pilot.roll) > .05 || fabs(pilot.pitch) > .05))
		    || !_loop.stepAngles(s, t, trace, z ? &height : nullptr, xy ? &horizontal : nullptr)) {
			clear();
			return false;
		}

		return true;
	}

private:
	QuadRateLoop _loop{};
	Nav _anchor{};
	Mode _mode{Mode::Stabilized};
	bool _started{}, _moving{};
};
}
