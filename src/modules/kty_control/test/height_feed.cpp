#include "../HeightControl.hpp"
#include <cassert>

using H = kty::HeightControl;
using Cmd = H::Command;

static void ground(Cmd mode, double goal, double rate, double acceleration, bool up)
{
	H controller;
	H::Input in{};
	H::Output out{};
	kty::VerticalObserver::Estimate eso{};
	eso.gain = 30.;
	in.position = 100.;
	in.idle = 3.;
	assert(controller.advance(in, eso, 1., false, 0., .07f, out));
	in.command = mode;
	in.goal = goal;
	in.feed_velocity = rate;
	in.feed_acceleration = acceleration;
	assert(controller.advance(in, eso, 1., false, 4., .07f, out));
	assert(out.mode == mode && out.throttle == (up ? 4. + 20. * kty::Timing::control_dt : 3.));
	assert(out.trajectory.value == 100. && (out.trajectory.third > 0.) == up);

	in.command = Cmd::Continue;
	in.goal = in.feed_velocity = in.feed_acceleration = 0.;
	assert(controller.advance(in, eso, 1., false, 4., .07f, out));
	assert(out.throttle == (up ? 4. + 20. * kty::Timing::control_dt : 3.));
	assert(controller.advance(in, eso, 1., true, 4., .07f, out) && out.mode == mode);
	in.feed_velocity = NAN;
	assert(!controller.advance(in, eso, 1., true, 4., .07f, out));
	in.feed_velocity = 1.;
	in.feed_acceleration = INFINITY;
	assert(!controller.advance(in, eso, 1., true, 4., .07f, out));
}

int main()
{
	ground(Cmd::OffboardPosition, 110., 0., 0., true);
	ground(Cmd::OffboardPosition, 109.999, 0., 0., false);
	ground(Cmd::OffboardPosition, 110., -.001, 1., false);
	ground(Cmd::OffboardPosition, 110., 1., -.001, false);
	ground(Cmd::OffboardVelocity, 0., 10., 0., true);
	ground(Cmd::OffboardVelocity, 0., 9.999, 1., false);
	ground(Cmd::OffboardVelocity, 0., 10., -.001, false);
}
