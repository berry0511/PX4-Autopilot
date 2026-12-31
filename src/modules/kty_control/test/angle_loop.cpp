#include "../QuadRateLoop.hpp"
#include "PlantFeedback.hpp"
#include <cassert>
#include <cstdio>

int main()
{
	using Loop = kty::QuadRateLoop;
	Loop loop;
	PlantFeedback plant;
	Loop::Sample s{};
	Loop::Trace out{};
	Loop::AngleTarget t{};
	s.cosine = 1.;
	t.gain_scale = 1.;
	t.throttle = 32.;
	t.yaw = 3.13;
	t.angles(2) = 3.16;
	assert(loop.reset(true));
	unsigned allocations{}, limited{};
	double previous{};

	for (int i = 0; i < 16000; ++i) {
		s.time_us += kty::Timing::period_us;
		s.airborne = i >= 200 && i < 15000;
		t.pre_rp = t.pre_yaw = s.airborne;
		t.angles(0) = i < 400 ? 0. : .5 * sin(i * .02);
		t.angles(1) = i < 400 ? 0. : .3 * cos(i * .01);
		t.gain_scale = i < 8000 ? 1. : .8;
		assert(loop.stepAngles(s, t, out));

		if ((i + 1) % kty::Timing::control_divisor != 0) {
			assert(out.allocation_time == s.time_us - kty::Timing::period_us);
			assert(fabs(previous - out.tracking.rate(0)) < 1.e-12);

		} else {
			assert(out.allocation_time == s.time_us);
			++allocations;
#ifdef KTY_PX4_ALLOCATION
			plant.apply(s, out);
			limited += plant.clipped;
#else
			limited += out.allocation.rp_scale < 1. || out.allocation.yaw_scale < 1.;
#endif
		}

		previous = out.tracking.rate(0);

		if (i < 200) {
			assert(out.request.norm() < 1.e-12);
		}

		if (i == 399) {
			assert(out.tracking.rate(2) > 0. && out.tracking.rate(2) < 1.);
		}
	}

	assert(allocations == 16000 / kty::Timing::control_divisor);
	s.time_us += kty::Timing::period_us;
	assert(!loop.step(s, {}, out) && !out.allocation_time);
	assert(!loop.stepAngles(s, t, out));
	assert(loop.reset(true));
	t.yaw = NAN;
	assert(!loop.stepAngles(s, t, out));
	printf("16000 ticks, %u allocations, %u limited, state %zu bytes\n", allocations, limited, sizeof(loop));
}
