#include "../MotionHeading.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

int main()
{
	using M = kty::MotionHeading;
	using V = matrix::Vector3d;
	assert(M::gain(30, 100) == 0 && M::gain(100, 30) == 0 && M::gain(30, 30) == 0);
	assert(M::gain(200, 200) == 2.25 && M::gain(100, 131) == 0 && M::gain(100, NAN) == 0);
	for (int hz : {250, 800}) {
		const unsigned us = 1000000 / hz;
		const double dt = us * 1.e-6;
		for (double offset : {-35., 35., 0.}) {
			M motion;
			kty::HeadingFrames f;
			f.alignNorth(6., dt, true);
			f.seedMagnetic(0., .5);
			f.health = -1.f;
			const auto target = f.up(offset * M_PI / 180.);
			const auto H = target * f.absolute;
			const auto one = [&](int i, uint64_t session, bool flying) {
				const double a = 400. * sin(i * dt);
				const V b = H.rotateVector(V{0., a, 0.});
				motion.step(f, 1000000 + i * us, session, dt, 0., {a, 0., 0.}, {b(1), b(0), 0.}, flying);
			};
			for (int i = 0; i < 5 * hz; ++i) { one(i, 1, false); }
			assert(!motion.updates && f.health == -1.f);
			for (int i = 5 * hz; i < 15 * hz; ++i) { one(i, 1, true); }
			assert(f.health == 100.f);
			f.health = -3.f;
			const double result = f.motion_enu * 180. / M_PI;
			printf("%d Hz offset %.2f applied %.7f eligible %u\n", hz, offset, result, motion.updates);
			assert(fabs(result - offset) < .01 && motion.updates && f.declination_deg == 6.);
			const auto n = motion.updates;
			const auto frozen = f.motion_enu;
			for (int i = 15 * hz; i < 16 * hz; ++i) { one(i, 2, true); }
			one(16 * hz, 0, true);
			motion.step(f, 18000000, 2, dt, 0., {NAN, 0., 0.}, {}, true);
			f.dao_connected = true;
			for (int i = 17 * hz; i < 23 * hz; ++i) { one(i, 3, true); }
			assert(f.health == -3.f && motion.updates == n && f.motion_enu == frozen && !motion.weight);
		}
		M history;
		kty::HeadingFrames frames;
		frames.seedMagnetic(0., .5);
		// Endpoints on either side of the branch cut. PVT is one tick in the future
		// on delivery, and changes only at 10 Hz. Delay includes half a GNSS period.
		for (int i = 0; i < 26 * hz; ++i) {
			const uint64_t t = 1000000 + i * us;
			const int j = i / (hz / 10);
			const double v = 350. * sin(.1 * j);
			const double force = 350. * cos(i * dt);
			const double p = M_PI / 180.;
			const auto old = history.updates;
			history.observe(frames, t, 2, dt, .05, {-force * cos(p), force * sin(p), 0.},
					1000000 + j * 100000 + us, {-v * cos(p), -v * sin(p), 0.}, i >= hz * 4, i < 23 * hz);
			if (i < hz * 7 || i >= 23 * hz || i % (hz / 10) == 0) { assert(history.updates == old); }
		}
		printf("%d Hz sparse wrap %.5f updates %u\n", hz, frames.motion_enu * 180. / M_PI, history.updates);
		assert(history.updates && fabs(frames.motion_enu * 180. / M_PI - 2.) < .1);
	}
}
