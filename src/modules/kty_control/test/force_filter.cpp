#include "../HorizontalDisturbance.hpp"
#include <cassert>
#include <cstdio>

int main()
{
	using T = kty::Timing;
	using V = matrix::Vector3d;
	kty::HorizontalDisturbance wind{};
	const V upright{0., 0., 1.};
	const V g{0., 0., 980.665};
	uint64_t t = 1000000;
	for (int i = 0; i < 2 * int(T::observer_hz); ++i) {
		t += T::period_us;
		const auto out = wind.update(t, true, {100., 0., g(2)}, upright);
		assert(out.isAllFinite() && fabs(out(1)) < 1.e-9);
		assert((wind.update(t, true, g, upright) - out).norm() < 1.e-12);
		if (i > int(T::observer_hz)) { assert(out(0) > 0.); }
	}
	const auto last = t;
	t += 2 * T::period_us;
	assert(wind.update(t, true, {100., 0., g(2)}, upright, last, last + T::period_us)(0) > 0.);
	assert(wind.joinedPairs() == 1 && !wind.gapResets());
	t += 2 * T::period_us;
	assert(wind.update(t, true, g, upright, last, t - T::period_us).norm() < 1.e-8);
	assert(wind.gapResets() == 1);
	t += 3 * T::period_us;
	for (int i = 0; i < 300; ++i) {
		t += T::period_us;
		assert(wind.update(t, true, g, upright).norm() < 1.e-8);
	}
	assert(wind.update(t, false, g, upright).norm() < 1.e-8);
	kty::ObserverSection a{}, b{};
	a.lowpass(T::observer_hz, 50., .125);
	b.lowpass(T::observer_hz, 50., .375);
	a.seed(100.);
	b.seed(100.);
	assert(fabs(b.apply(a.apply(100.)) - 100.) < 1.e-8);
	double power = 0.;
	for (unsigned i = 0; i < 2 * T::observer_hz; ++i) {
		const double y = b.apply(a.apply(sin(2. * M_PI * 50. * i / T::observer_hz)));
		if (i >= T::observer_hz) { power += y * y; }
	}
	assert(fabs(power / T::observer_hz - .25) < 1.e-8);
	printf("PASS %u Hz control acceleration: DC, cutoff, duplicate, gap, ground\n", T::observer_hz);
}
