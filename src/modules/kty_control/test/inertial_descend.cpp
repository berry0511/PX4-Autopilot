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
		M modes{};
		M::Nav nav{};
		Loop::Sample s{};
		Loop::Trace trace{};
		nav.z = true;
		nav.down = -8.;
		s.cosine = 1.;
		double applied = hover;
		double drive = hover;
		unsigned descents = 0;

		for (unsigned i = 0; i < T::observer_hz * 8; ++i) {
			const unsigned phase = i / T::observer_hz;
			const bool blind = phase >= 3 && phase < 7;
			const bool descend = phase >= 4 && blind;
			const auto mode = blind ? M::Mode::Stabilized : M::Mode::Altitude;
			const auto guidance = blind ? (descend ? G::InertialDescend : G::Level) : G::Pilot;
			s.time_us += T::period_us;
			s.applied.collective = applied;
			drive += (applied - drive) * (T::period_us * 1.e-6 / .07);
			s.up_acceleration = blind ? (drive / hover - 1.) * 980.665 : (!phase ? 100. : 0.);
			nav.z = !blind;
			nav.down = blind ? NAN : -8.;
			nav.vd = blind ? NAN : 0.;
			nav.ad = blind ? NAN : -.01 * s.up_acceleration;
			assert(modes.step(mode, {0., 0., 0., !phase ? .5 : 0.}, nav, s, 0., trace, 0, guidance));
			if (trace.allocation_time != s.time_us) { continue; }
			if (phase >= 2) {
				assert(modes.airborne() && trace.throttle > 0. && trace.throttle < 100.);
			}
			if (blind) {
				assert(!std::isfinite(modes.allocationDown()));
				const double expected = trace.vertical.hover - (descend ? 30. : 0.) / trace.vertical.gain;
				assert(fabs(trace.throttle - expected) < 1.e-6);
				if (descend) { ++descents; }
			}
			applied = phase < 3 ? hover : trace.throttle;
			if (i + 1 == 7 * T::observer_hz) {
				printf("%u Hz hover %.1f%% demand %.3f%% up %.2f cm/s^2\n",
				       unsigned(T::observer_hz), hover, applied, s.up_acceleration);
				assert(fabs(s.up_acceleration + 30.) < 2.);
			}
		}

		assert(descents == 3 * T::control_hz);
		s.stopped = true;
		s.time_us += T::period_us;
		assert(!modes.step(M::Mode::Stabilized, {}, {}, s, 0., trace, 0, G::InertialDescend));
		modes.clear();
		s.stopped = false;
		s.time_us += T::period_us;
		assert(!modes.step(M::Mode::Stabilized, {}, {}, s, 0., trace, 0, G::InertialDescend));
	}
}
