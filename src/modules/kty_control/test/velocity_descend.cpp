#include "../PilotModes.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

using M = kty::PilotModes;
using G = M::Guidance;
using Loop = kty::QuadRateLoop;
using T = kty::Timing;

int main()
{
	for (double hover : {35., 55., 75.}) {
		M normal{}, partial{};
		M::Nav nav{};
		Loop::Sample s{};
		Loop::Trace a{}, b{};
		s.cosine = 1.;
		s.applied.collective = hover;
		unsigned tracked = 0;

		for (unsigned i = 0; i < T::observer_hz * 9; ++i) {
			const unsigned phase = i / T::observer_hz;
			s.time_us += T::period_us;
			s.up_acceleration = !phase ? 100. : 0.;
			const bool blind = phase == 5;
			const bool speed = phase == 3 || phase == 4 || phase == 6;
			const auto mode = blind ? M::Mode::Stabilized : M::Mode::Altitude;
			const auto guidance = blind ? G::InertialDescend : (phase == 3 ? G::VerticalHold : phase >= 4 ? G::Descend : G::Pilot);
			nav.z = !blind;
			nav.down = blind ? NAN : -8.;
			nav.vd = blind ? NAN : (phase >= 4 ? .68 : 0.);
			nav.ad = blind ? NAN : -.01 * s.up_acceleration;
			nav.down_speed = .68;
			auto degraded = nav;

			if (speed) {
				degraded.z = false;
				degraded.velocity_only = true;
				degraded.down = NAN;
			}

			const M::Pilot pilot{0., 0., 0., !phase ? .5 : 0.};
			assert(normal.step(mode, pilot, nav, s, 0., a, 0, guidance));
			assert(partial.step(mode, pilot, degraded, s, 0., b, 0, guidance));
			// A reset discards the retained command on the intervening
			// observer-only tick. Every actual allocation must still be due.
			assert((a.allocation_time == s.time_us) == (b.allocation_time == s.time_us));
			assert((b.allocation_time == s.time_us) == ((i + 1) % T::control_divisor == 0));

			if (phase == 7 && i % T::observer_hz == 0 && T::control_divisor > 1) {
				assert(!b.allocation_time && a.allocation_time < s.time_us);
			}

			if (b.allocation_time != s.time_us || phase < 2) { continue; }

			assert(partial.airborne() && b.throttle > 0. && b.throttle < 100.);

			if (speed) {
				assert(b.height.mode == kty::HeightControl::Command::Velocity);
				assert(fabs(partial.allocationDown() - (phase == 3 ? 0. : .68)) < 1.e-6);
				assert(fabs(a.throttle - b.throttle) < 1.e-6);
				++tracked;
			}
		}

		assert(tracked == 3 * T::control_hz);
		printf("%u Hz hover %.0f: %u velocity-only allocations matched\n", unsigned(T::control_hz), hover, tracked);
	}

	kty::HeightControl::Input bad{};
	bad.position = NAN;
	bad.velocity_only = true;
	assert(!bad.valid());
	bad.command = kty::HeightControl::Command::Velocity;
	assert(bad.valid());
	bad.velocity = NAN;
	assert(!bad.valid());
}
