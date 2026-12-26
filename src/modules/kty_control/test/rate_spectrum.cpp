#include "../QuadRateLoop.hpp"
#include "PlantFeedback.hpp"
#include <cassert>
#include <cstdio>

int main()
{
	using namespace kty;
	RateSpectrum::Basis basis;
	RateSpectrum spectrum;
	assert(!spectrum.update(basis, NAN, 800., 1.));
	assert(!spectrum.update(basis, 0., 800., 0.));
	assert(spectrum.update(basis, 0., 800., 1., 5.) && !spectrum.band(1).width);
	assert(spectrum.update(basis, 0., 800., 1., 800. / 3. - 5.) && !spectrum.band(1).width);
	assert(spectrum.update(basis, 0., 800., 1., 75.) && spectrum.band(1).width == 60.);
	spectrum.reset();

	for (unsigned i = 0; i < 160; ++i) {
		assert(spectrum.update(basis, sin(M_PI * .25 * i), 800., 1.));
	}

	assert(fabs(spectrum.bin(10).im + .5) < 1.e-6);

	for (unsigned i = 0; i < 80; ++i) {
		assert(spectrum.update(basis, 0., 800., 1.));
	}

	for (unsigned i = 0; i < 40; ++i) {
		assert(hypot(spectrum.bin(i).re, spectrum.bin(i).im) < 1.e-12);
	}

	spectrum.reset();
	assert(spectrum.update(basis, 0., 800., 1., 30.));

	for (unsigned i = 0; i < 560; ++i) {
		assert(spectrum.update(basis, 0., 800., 1.) && spectrum.band(1).center == 30.);
	}

	assert(spectrum.update(basis, 0., 800., 1.) && !spectrum.band(1).center);

	QuadRateLoop loop;
	QuadRateLoop::Sample s{};
	QuadRateLoop::Target target{};
	QuadRateLoop::Trace out{};
	target.gain_scale = s.cosine = 1.;
	target.throttle = 35.;
	// At 250 Hz the initial window can acquire an adjacent bin. After
	// the first full window verify the exact tracking law toward bin 10.
	constexpr double tone = Timing::observer_hz / 8.;
	const auto inject = [&](unsigned i) {
		const double before = out.notch_hz[0][0];
		s.time_us += Timing::period_us;
		s.gyro(0) = .5 * sin(M_PI * .25 * i);
		assert(loop.step(s, target, out));
		if (i >= RateSpectrum::length) {
			const double expected = before + .3 / Timing::observer_hz * (tone - before);
			assert(fabs(out.notch_hz[0][0] - expected) < 1.e-12);
		}
	};
	assert(loop.reset());

	for (unsigned i = 0; i < 800; ++i) {
		inject(i);
		assert(!out.notch_hz[1][0] && !out.notch_hz[2][0]);
	}

	assert(Timing::observer_hz == 800 ? out.notch_hz[0][0] == tone :
	       fabs(out.notch_hz[0][0] - tone) < .5 * Timing::observer_hz / RateSpectrum::length);
	assert(loop.reset());
	s.gyro.zero();
	s.time_us += kty::Timing::period_us;
	assert(loop.step(s, target, out) && !out.notch_hz[0][0]);
	// A large demand after acquisition must still exercise the real allocation limits.
	for (unsigned i = 0; i < 800; ++i) {
		inject(i);
	}

	assert(Timing::observer_hz == 800 ? out.notch_hz[0][0] == tone :
	       fabs(out.notch_hz[0][0] - tone) < .5 * Timing::observer_hz / RateSpectrum::length);
	target.rate = {40., -20., 60.};
	s.time_us += kty::Timing::period_us;
	assert(loop.step(s, target, out) && out.allocation_time == s.time_us);
#ifdef KTY_PX4_ALLOCATION
	PlantFeedback plant;
	plant.apply(s, out);
	assert(plant.clipped);
#else
	assert(out.allocation.rp_scale < 1. && out.allocation.yaw_scale < 1.);
#endif
	printf("PASS spectral normalization, expiry, axis isolation and reset; loop %zu bytes\n", sizeof(loop));
}
