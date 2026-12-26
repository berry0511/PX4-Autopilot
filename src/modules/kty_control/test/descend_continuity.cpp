#include "../PilotModes.hpp"
#include <cstdio>
#include <cassert>
using T = kty::Timing;
using M = kty::PilotModes;
using G = M::Guidance;
int main()
{
	M modes{};
	M::Nav nav{};
	kty::QuadRateLoop::Sample s{};
	kty::QuadRateLoop::Trace tr{};
	s.cosine = 1.;
	unsigned passed = 0;
	bool cleared = false;

	for (unsigned i = 0; i < T::observer_hz * 10; i++) {
		// Synthetic applied feedback drives the ESO hover estimate below 2%.
		const unsigned sec = i / T::observer_hz;
		const bool speed = sec == 6;
		nav.z = sec < 3 || sec == 8;
		nav.velocity_only = speed;
		nav.continue_descent = sec >= 4;
		nav.down = nav.z ? -2. : NAN;
		nav.vd = (nav.z || speed) ? 0. : NAN;
		nav.ad = (nav.z || speed) ? (!sec ? -1. : 0.) : NAN;
		nav.down_speed = .5;
		s.time_us += T::period_us;
		s.applied.collective = sec < 3 ? 55. : 1.;
		s.up_acceleration = !sec ? 100. : 0.;
		const auto mode = nav.z || speed ? M::Mode::Altitude : M::Mode::Stabilized;
		const auto g = sec < 3 ? G::Pilot : (nav.z || speed ? G::Descend : G::InertialDescend);
		bool ok = modes.step(mode, {0.,0.,0., !sec ? .5 : 0.}, nav, s, 0., tr, 0, g);
		assert(ok);
		if (sec == 2) {assert(modes.airborne());}
		if (sec > 3 && !modes.airborne() && !cleared) {
			printf("MAX cleared at %llu hover %.6f\n",(unsigned long long)s.time_us,tr.vertical.hover);
			cleared = true;
		}
		if (cleared && tr.allocation_time == s.time_us) {
			assert(tr.request.isAllFinite());
			if (sec >= 5) {assert(tr.throttle > 0.);++passed;}
		}
	}
	printf("fresh %u\n",passed);
	assert(cleared && passed == T::control_hz * 5);

	// Only a native landing capture in the caller selects GroundIdle.
	for (unsigned i = 0; i < T::observer_hz; ++i) {
		s.time_us += T::period_us;
		nav.vd = i % 2 ? 0. : NAN;
		assert(modes.step(M::Mode::Stabilized, {}, nav, s, 0., tr, 0, G::GroundIdle));
		if (tr.allocation_time == s.time_us) {
			assert(tr.throttle == 0. && tr.request.norm() == 0.);
		}
	}

	assert(!modes.continuingDescent());
	s.time_us += T::period_us;
	assert(!modes.step(M::Mode::Stabilized, {}, nav, s, 0., tr, 0, G::InertialDescend));
	modes.clear();
	assert(!modes.continuingDescent());
	assert(!modes.step(M::Mode::Stabilized, {}, nav, s, 0., tr, 0, G::InertialDescend));
}
