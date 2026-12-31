#include "../QuadRateLoop.hpp"
#include <cassert>

int main()
{
	using Mode = kty::AngleTracker::YawCommand;
	kty::AngleTracker tracker;
	kty::AngleTracker::Output o{};
	auto step = [&](double yaw, double rate, bool air, Mode mode, double goal) {
		assert(tracker.advance({0., 0., goal}, yaw, air, {}, {0., 0., rate}, {}, o, mode));
	};
	step(1., 0., false, Mode::Lock, 0.);
	step(1.5, 0., false, Mode::Lock, 0.);
	step(1.5, 0., true, Mode::Lock, 0.);
	assert(o.rate(2) == 0. && o.yaw_mode == Mode::Angle);

	for (int i = 0; i < 400; ++i) {
		step(1.5, .2, true, Mode::Rate, .8);
	}

	assert(o.rate(2) > .7 && o.yaw_mode == Mode::Rate);

	for (int i = 0; i < 1300; ++i) {
		step(1.6, .050001, true, Mode::Lock, 0.);
		assert(o.yaw_mode == Mode::Lock);
	}

	assert(fabs(o.rate(2)) < .001);
	step(1.7, -.05, true, Mode::Lock, 0.);
	assert(o.yaw_mode == Mode::Angle && o.acceleration(2) == o.tracker_acceleration(2));
	step(1.8, -.05, true, Mode::Lock, 0.);
	assert(o.rate(2) < -.39 && o.rate(2) > -.41);
	step(1.8, 0., false, Mode::Rate, 1.);
	assert(o.rate(2) == 0. && o.yaw_mode == Mode::Rate);
	step(1.8, 0., false, Mode::Lock, 0.);
	assert(o.yaw_mode == Mode::Lock);
	step(1.8, 0., true, Mode::Lock, 0.);
	assert(o.yaw_mode == Mode::Angle);

	using Loop = kty::QuadRateLoop;
	Loop loop;
	Loop::Sample s{};
	Loop::AngleTarget t{};
	Loop::Trace out{};
	s.cosine = t.gain_scale = 1.;
	t.throttle = 35.;
	t.angles(2) = .5;
	assert(loop.reset(true));

	for (unsigned i = 0; i < 4000; ++i) {
		s.time_us += kty::Timing::period_us;
		t.pre_yaw = s.airborne = i >= 2;
		t.yaw_command = i < 800 ? Mode::Rate : Mode::Lock;
		assert(loop.stepAngles(s, t, out));

		if (i == 800 && kty::Timing::control_divisor > 1) {
			assert(out.tracking.yaw_mode == Mode::Rate);
		}

		if (i == 799 + kty::Timing::control_divisor) {
			assert(out.tracking.yaw_mode == Mode::Lock);
		}
	}

	t.yaw_command = static_cast<Mode>(255);
	s.time_us += kty::Timing::period_us;
	assert(!loop.stepAngles(s, t, out) && !out.allocation_time);
}
