#include "../QuadRateLoop.hpp"
#include "PlantFeedback.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

using Height = kty::HeightControl;
using Cmd = Height::Command;

int main()
{
	Height control;
	Height::Input in{};
	Height::Output out{};
	kty::VerticalObserver::Estimate eso{};
	eso.gain = 30.;
	in.idle = 3.;
	in.command = Cmd::Takeoff;
	in.goal = 0.;
	assert(!control.advance(in, eso, 1., false, 0., .07f, out));
	assert(!Height::Input::validTakeoff(-1.) && !Height::Input::validTakeoff(NAN));
	assert(!Height::Input::validTakeoff(INFINITY) && Height::Input::validTakeoff(.01));
	in.goal = 9.99;
	assert(control.advance(in, eso, 1., false, 0., .07f, out));
	assert(!control.advance(in, eso, 1., true, 0., .07f, out));
	in.command = Cmd::Velocity;

	for (double goal : {-10., 0., 10.}) {
		in.goal = goal;
		assert(control.advance(in, eso, 1., false, 4., .07f, out));
		assert(out.trajectory.first == 35. && out.throttle == (goal > 0. ? 4. + 20. * kty::Timing::control_dt : in.idle));
	}

	in.command = Cmd::Lock;
	assert(control.advance(in, eso, 1., false, 4., .07f, out));
	assert(out.mode == Cmd::Position && out.throttle == in.idle);

	// Already mapped pilot demand must reach track3, not just its intent report.
	for (auto cmd : {Cmd::Velocity, Cmd::OffboardVelocity}) {
		Height rate;
		rate.capture(0., 0.);
		Height::Input up{};
		up.command = cmd;
		up.goal = up.feed_velocity = 720.;
		for (unsigned i = 0; i < 6 * kty::Timing::control_hz; ++i) {
			assert(rate.advance(up, eso, 1., true, 35., .07f, out));
			up.velocity = out.trajectory.first;
			up.position = out.trajectory.value;
		}
		assert(fabs(out.trajectory.first - (cmd == Cmd::Velocity ? 720. : 500.)) < .1);
	}

	for (double hover : {25., 40., 55.}) {
		PlantFeedback plant;
		kty::QuadRateLoop loop;
		assert(loop.reset(true, true, true, true));
		kty::QuadRateLoop::Sample s{};
		kty::QuadRateLoop::AngleTarget t{};
		kty::QuadRateLoop::Trace trace{};
		kty::HorizontalControl::Input xy{};
		Height::Input z{};
		t.gain_scale = s.cosine = 1.;
		double drive{}, locked{};
		unsigned locks{};

		for (int i = 0; i < 24000; ++i) {
			s.time_us += kty::Timing::period_us;
			const bool lifted = drive > hover || z.position > 0.;
			s.up_acceleration = z.acceleration = lifted ? 980.665 * (drive / hover - 1.) : 0.;
			z.position += z.velocity / double(kty::Timing::observer_hz) + z.acceleration / (2. * kty::Timing::observer_hz * kty::Timing::observer_hz);
			z.velocity += z.acceleration / double(kty::Timing::observer_hz);
			z.command = Cmd::Continue;

			if (i == 1 || i == 12001) {
				z.command = Cmd::Velocity;
				z.goal = i == 1 ? 80. : -40.;

			} else if (i == 5601 || i == 15201) {
				z.command = Cmd::Lock;
			}

			const auto prior = trace.height.mode;
			assert(loop.stepAngles(s, t, trace, &z, &xy));
			drive += (plant.apply(s, trace).collective - drive) / (double(kty::Timing::observer_hz) * static_cast<double>(.07f));

			if (prior == Cmd::Lock && trace.height.mode == Cmd::Position) {
				assert(trace.flight.airborne && fabs(z.velocity) <= 10.);
				assert(trace.height.trajectory.value == z.position);
				assert(trace.height.velocity == trace.height.trajectory.first);
				locked = z.position;
				++locks;
			}

			if (i == 12000 || i == 23999) {
				printf("hover %.0f lock %u at %.3f cm end %.3f speed %.4f\n", hover, locks, locked, z.position, z.velocity);
				assert(locks == (i == 12000 ? 1u : 2u) && fabs(z.position - locked) < 1. && fabs(z.velocity) < 1.);
			}
		}
	}
}
