#include "../QuadRateLoop.hpp"
#include <cassert>
#include <initializer_list>

using Tracker = kty::AngleTracker;
using Command = Tracker::YawCommand;
using Reference = Tracker::YawReference;

static double response(Command command, double request, const Reference &ref)
{
	Tracker tracker;
	Tracker::Output o{};
	assert(tracker.advance({}, 0., false, {}, {}, {}, o));
	assert(tracker.advance({0., 0., request}, 0., true, {}, {}, {}, o, command, &ref));

	for (int i = 0; i < 79; ++i) {
		assert(tracker.advance({}, 0., true, {}, {}, {}, o, Command::Continue));
	}

	return o.rate(2);
}

int main()
{
	const Reference ref{.1, .4, .2, 0.};
	assert(response(Command::Absolute, .2, ref) == 0.);
	assert(response(Command::Offboard, .4, ref) == 0.);
	assert(response(Command::Absolute, .3, ref) > 0.);
	assert(response(Command::Offboard, .3, ref) < 0.);
	assert(response(Command::Offboard, .4, {.1, .4, .2, .7}) > 0.);
	assert(response(Command::OffboardRelative, 0., {.1, .4, .2, -.7}) < 0.);
	assert(response(Command::Relative, 1.5 * M_PI, ref) > 0.);
	assert(response(Command::Absolute, 1.5 * M_PI, {0., 0., 0., 0.}) < 0.);

	for (double sign : {-1., 1.}) {
		assert(sign * response(Command::Absolute, sign * M_PI, {0., 0., 0., 0.}) > 0.);
	}

	Tracker tracker;
	Tracker::Output o{};
	assert(!tracker.advance({}, 0., true, {}, {}, {}, o, Command::Absolute));
	assert(!tracker.advance({}, 0., true, {}, {}, {}, o, Command::Offboard));
	assert(!tracker.advance({0., 0., 1.e20}, 0., true, {}, {}, {}, o, Command::Absolute, &ref));

	using Loop = kty::QuadRateLoop;
	Loop loop;
	Loop::Sample s{};
	Loop::Trace out{};
	Loop::AngleTarget t{};
	assert(loop.reset(true));
	t.gain_scale = s.cosine = 1.;
	t.throttle = 32.;
	t.yaw_reference = {.1, .2, .1, .5};

	for (int i = 0; i < 4000; ++i) {
		s.time_us += kty::Timing::period_us;
		t.pre_yaw = s.airborne = i >= 2;
		t.yaw_command = i < 2 ? Command::Lock : i == 3 ? Command::OffboardRelative : Command::Continue;
		assert(loop.stepAngles(s, t, out));
	}

	assert(out.tracking.yaw_mode == Command::Offboard && out.allocation_time == s.time_us);
	t.yaw_reference.rate = NAN;
	t.yaw_command = Command::OffboardRelative;
	s.time_us += kty::Timing::period_us;
	assert(!loop.stepAngles(s, t, out));
}
