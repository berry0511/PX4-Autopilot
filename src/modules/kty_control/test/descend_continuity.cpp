#include "../PilotModes.hpp"
#include "../LandingIdle.hpp"
#include <cstdio>
#include <cassert>
#include <initializer_list>
using T = kty::Timing;
using M = kty::PilotModes;
using G = M::Guidance;
static void phase(unsigned delay_ms, uint64_t entry)
{
	M modes{};
	M::Nav nav{};
	kty::QuadRateLoop::Sample s{};
	kty::QuadRateLoop::Trace tr{};
	s.cosine = 1.;
	unsigned passed = 0;
	bool cleared = false;
	kty::LandingIdle state{};
	vehicle_land_detected_s report{};
	constexpr uint64_t arm = 100000, lift = 1500000;
	uint64_t sent = 0;
	report.timestamp = entry - 10000;

	for (unsigned i = 0; i < T::observer_hz * 10; i++) {
		// Synthetic applied feedback drives the ESO hover estimate below 2%.
		const unsigned sec = i / T::observer_hz;
		const bool speed = sec == 6;
		nav.z = s.time_us < entry || sec == 8;
		nav.velocity_only = speed;
		nav.continue_descent = modes.continuingDescent() && state.continuing(arm, lift, entry, sent);
		nav.down = nav.z ? -2. : NAN;
		nav.vd = (nav.z || speed) ? 0. : NAN;
		nav.ad = (nav.z || speed) ? (!sec ? -1. : 0.) : NAN;
		nav.down_speed = .5;
		s.time_us += T::period_us;
		s.applied.collective = sec < 3 ? 55. : 1.;
		s.up_acceleration = !sec ? 100. : 0.;
		const auto mode = nav.z || speed ? M::Mode::Altitude : M::Mode::Stabilized;
		const auto g = s.time_us <= entry ? G::Pilot : (nav.z || speed ? G::Descend : G::InertialDescend);
		bool ok = modes.step(mode, {0., 0., 0., !sec ? .5 : 0.}, nav, s, 0., tr, 0, g);
		if (!ok) { printf("stop delay=%u t=%llu MAX=%d report=%llu\n", delay_ms, (unsigned long long)s.time_us, modes.airborne(), (unsigned long long)report.timestamp); }
		assert(ok);
		if (s.time_us >= entry + delay_ms * 1000) { report.timestamp = entry + delay_ms * 1000; }
		if (tr.allocation_time == s.time_us && g == G::InertialDescend) {
			assert(!state.blindTouchdown(s.time_us, arm, lift, entry, report,
						     modes.airborne() || state.continuing(arm, lift, entry, sent), tr.throttle, .01));
			assert(modes.continuingDescent());
			state.blind_entry = entry;
			assert(!state.continuing(arm, lift, entry + 1, sent));
			assert(!state.continuing(arm, 0, entry, sent));
			assert(!state.continuing(entry + 1, lift, entry, sent));
			sent = s.time_us;
		}
		if (sec == 2) { assert(modes.airborne()); }
		if (sec > 3 && !modes.airborne() && !cleared) {
			printf("MAX cleared at %llu hover %.6f\n",(unsigned long long)s.time_us,tr.vertical.hover);
			cleared = true;
		}
		if (cleared && tr.allocation_time == s.time_us) {
			assert(tr.request.isAllFinite());
			if (sec >= 5) { assert(tr.throttle > 0.); ++passed; }
		}
	}
	assert(state.blind_not_landed > entry);
	report.timestamp = s.time_us;
	report.has_low_throttle = report.at_rest = report.maybe_landed = true;
	assert(!state.blindTouchdown(s.time_us, arm, lift, entry, report, false, 5., .01));
	report.landed = true;
	assert(state.blindTouchdown(s.time_us, arm, lift, entry, report, false, 5., .01));
	assert(!state.continuing(arm, lift, entry, sent));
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

int main()
{
	for (unsigned delay : {4u, 50u, 100u, 200u, 500u, 900u, 1000u}) {
		phase(delay, 3000000);
		phase(delay, 4300000);
	}
}
