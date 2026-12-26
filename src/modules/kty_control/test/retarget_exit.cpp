#include "../PilotModes.hpp"
#include <cassert>
#include <cstdio>

using M = kty::PilotModes;
using G = M::Guidance;
using Loop = kty::QuadRateLoop;
using T = kty::Timing;
using Z = kty::HeightControl::Command;

int main()
{
	unsigned failures = 0;

	for (int scenario = 0; scenario < 5; ++scenario) {
		M modes;
		Loop::Sample s{};
		Loop::Trace trace{};
		M::Nav nav{};
		s.cosine = 1.;
		s.applied.collective = 35.;
		nav.z = nav.xy = true;
		nav.down = -2.;
		nav.down_speed = .7;
		nav.takeoff_down = -9.;
		bool descending = false;
		bool recaptured = false;
		bool resumed = false;
		bool checked = false;

		for (unsigned i = 0; i < 10 * T::observer_hz; ++i) {
			const unsigned sec = i / T::observer_hz;
			s.time_us += T::period_us;
			s.up_acceleration = sec == 0 ? 100. : 0.;
			nav.ad = -.01 * s.up_acceleration;
			auto mode = M::Mode::Position;
			auto guidance = G::Pilot;

			if (scenario == 4 && sec >= 2 && sec < 4) {
				guidance = G::Land;

			} else if (sec == 4) {
				guidance = G::Takeoff;

			} else if (sec >= 5) {
				if (scenario == 1) { mode = M::Mode::Altitude; }
				if (scenario == 0 || scenario == 3) { guidance = G::Hold; }
				if (scenario == 4) {
					nav.east = 3.;
					nav.vd = sec == 5 ? -1. : 0.;
					guidance = G::Land;
				}
			}

			const M::Pilot pilot{0., 0., 0., sec == 0 ? .5 : 0.};
			assert(modes.step(mode, pilot, nav, s, 0., trace, 0, guidance, 0., scenario == 3));
			if (trace.allocation_time != s.time_us || sec < 2) { continue; }

			assert(modes.airborne());
			if (sec == 3 && trace.height.mode == Z::Velocity) { descending = true; }
			if (sec == 4) { assert(trace.height.mode == Z::Position); }

			if (scenario == 4 && sec >= 5) {
				// An earlier TAKEOFF position target is not a completed LAND brake.
				if (sec == 5) { assert(trace.height.mode == Z::Lock); }
				if (trace.height.mode == Z::Position) { recaptured = true; }
				if (trace.height.mode == Z::Velocity) {
					assert(recaptured);
					resumed = true;
				}
			}

			if (sec == 5 && !checked) {
				// Explicit cancel must brake; only natural completion keeps the goal.
				if (scenario == 4) { assert(descending); }
				const auto expected = scenario == 3 ? Z::Position : Z::Lock;
				printf("%u Hz scenario %d mode %u expected %u\n", unsigned(T::control_hz), scenario,
				       unsigned(trace.height.mode), unsigned(expected));
				failures += trace.height.mode != expected;
				checked = true;
			}
		}

		assert(checked);
		if (scenario == 4) { assert(resumed); }
		if (scenario < 3) {
			printf("cancel settled reference %.3f cm\n", trace.height.trajectory.value);
			failures += fabs(trace.height.trajectory.value - 200.) > 1.;
		}
	}

	assert(!failures);
}
