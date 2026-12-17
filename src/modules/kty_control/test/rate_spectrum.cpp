#include "../QuadRateLoop.hpp"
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
	assert(loop.reset());

	for (unsigned i = 0; i < 800; ++i) {
		s.time_us += 1250;
		s.gyro(0) = .5 * sin(M_PI * .25 * i);
		assert(loop.step(s, target, out));
		assert(!out.notch_hz[1][0] && !out.notch_hz[2][0]);
	}

	assert(out.notch_hz[0][0] == 100.);
	assert(loop.reset());
	s.gyro.zero();
	s.time_us += 1250;
	assert(loop.step(s, target, out) && !out.notch_hz[0][0]);
	// A large demand after acquisition must still exercise the real allocation limits.
	for (unsigned i = 0; i < 800; ++i) {
		s.time_us += 1250;
		s.gyro(0) = .5 * sin(M_PI * .25 * i);
		assert(loop.step(s, target, out));
	}

	assert(out.notch_hz[0][0] == 100.);
	target.rate = {40., -20., 60.};
	s.time_us += 1250;
	assert(loop.step(s, target, out) && out.allocation_time == s.time_us);
	assert(out.allocation.rp_scale < 1. && out.allocation.yaw_scale < 1.);
	printf("PASS spectral normalization, expiry, axis isolation and reset; loop %zu bytes\n", sizeof(loop));
}
