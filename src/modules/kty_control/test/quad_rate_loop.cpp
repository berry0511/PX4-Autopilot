#include "../QuadRateLoop.hpp"
#include <cassert>
#include <cstdio>

int main()
{
	using Loop = kty::QuadRateLoop;
	Loop loop;
	Loop::Sample s{};
	Loop::Target t{};
	Loop::Trace out{};
	s.time_us = 1250;
	s.cosine = 1.;
	t.throttle = 50.;
	t.gain_scale = .8;
	t.rate = matrix::Vector3d{40., -20., 60.};
	assert(!loop.step(s, t, out));
	assert(loop.reset());
	assert(loop.step(s, t, out) && !out.allocation_time);
	s.time_us += 1250;
	assert(loop.step(s, t, out) && out.allocation_time == 2500);
	assert(out.allocation.rp_scale < 1. && out.allocation.yaw_scale < 1.);
	const auto held = out.allocation;
	t.rate.zero();
	t.gain_scale = 1.2;
	s.time_us += 1250;
	assert(loop.step(s, t, out) && out.allocation_time == 2500);
	assert((held.realized - out.allocation.realized).norm() < 1.e-12);
	assert(fabs(out.axes[0].power - held.realized(0) * 5.5 * .8 / (800. * double(.07f))) < 1.e-12);
	assert(fabs(out.axes[2].power - held.realized(2) * .8) < 1.e-12);
	assert(fabs(out.vertical.force - held.collective * 10. / (800. * double(.07f))) < 1.e-10);
	assert(!loop.step(s, t, out) && !out.allocation_time);
	s.time_us += 1250;
	assert(!loop.step(s, t, out));
	assert(loop.reset() && loop.step(s, t, out));
	s.time_us += 2500;
	assert(!loop.step(s, t, out));
	assert(loop.reset());
	t.throttle = -1.;
	assert(!loop.step(s, t, out));
	t.throttle = 35.;
	assert(loop.reset());
	unsigned updates{}, limited{};

	for (int i = 0; i < 8000; ++i) {
		s.time_us += 1250;
		s.airborne = i > 500;
		t.pre_rp = i > 300;
		t.pre_yaw = i > 400;
		t.rate = matrix::Vector3d{sin(i * .01), cos(i * .015), 2. * sin(i * .02)};
		t.gain_scale = i < 4000 ? 1. : .7;
		s.gyro = t.rate * .7;
		assert(loop.step(s, t, out));

		if (out.allocation_time == s.time_us) {
			++updates;
			limited += out.allocation.rp_scale < 1. || out.allocation.yaw_scale < 1.;

			for (const double motor : out.allocation.rotor) {
				assert(motor >= 0. && motor <= 100.);
			}
		}
	}

	assert(updates == 4000);
	printf("8000 observer ticks, %u allocations, %u limited; state %zu bytes\n", updates, limited, sizeof(loop));
}
