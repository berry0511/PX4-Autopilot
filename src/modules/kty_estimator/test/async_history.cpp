#include "../PositionHealth.hpp"
#include "../MotionHeading.hpp"
#include <cassert>
#include <cstdio>

int main()
{
	kty::AccMidHistory h{};
	kty::HeadingFrames frames;
	frames.seedMagnetic(0., .5);
	kty::MotionHeading m;
	bool ok{};
	const uint64_t start = (1ULL << 32) - 250000;

	for (unsigned i = 0; i < 22000; ++i) {
		const uint64_t t = i * 1497ULL;
		const double dt = i && t / 1233 - (t - 1497) / 1233 == 2 ? .002466 : .001233;
		h.push(start + t, {double(i), 0., 0.});
		const auto v = h.read(.15, ok);
		assert(ok == (i >= 101));
		if (ok) { assert(v(0) == double(i - 100)); }
		const double rate = 2. * M_PI * .34;
		const double phase = rate * (double(t / 100000) * .1 - .1) + M_PI / 9.;
		m.observe(frames, start + t, 1, dt, .15,
			  {150. * cos(rate * t * 1.e-6), 150. * sin(rate * t * 1.e-6), 0.},
			  start + t / 100000 * 100000, {150. / rate * sin(phase), -150. / rate * cos(phase), 0.}, true, true);
	}

	printf("two-window updates %u deg %.4f\n", m.updates, frames.motion_enu * 180. / M_PI);
	assert(m.updates > 1000 && fabs(frames.motion_enu - M_PI / 9.) < .02);
	h.push(start + 40000000, {});
	h.read(.15, ok);
	assert(!ok);
	h.push(start, {});
	h.read(.001, ok);
	assert(!ok);
	h.read(NAN, ok);
	assert(!ok);
}
