#include "../QuadRateLoop.hpp"
#include "PlantFeedback.hpp"
#include <cassert>
#include <cstdio>

int main()
{
	using Loop = kty::QuadRateLoop;
	using Time = kty::Timing;
	Loop loop;
	PlantFeedback plant;
	Loop::Sample s{};
	Loop::Target t{};
	Loop::Trace out{};
	s.time_us = Time::period_us;
	s.cosine = 1.;
	t.throttle = 50.;
	t.gain_scale = .8;
	t.rate = matrix::Vector3d{40., -20., 60.};
	assert(!loop.step(s, t, out));
	assert(loop.reset());
	if (Time::control_divisor == 2) {
		assert(loop.step(s, t, out) && !out.allocation_time);
		s.time_us += Time::period_us;
	}
	assert(loop.step(s, t, out) && out.allocation_time == s.time_us);
	const auto held = plant.apply(s, out);
#ifdef KTY_PX4_ALLOCATION
	assert(plant.clipped);
	// Consume the completed external allocation one observer tick later.
	s.time_us += Time::period_us;
	assert(loop.step(s, t, out));
	assert((held.realized - out.allocation.realized).norm() < 1.e-12);
	assert(out.axes[0].power == 0. && out.vertical.force == 0.);
#else
	assert(out.allocation.rp_scale < 1. && out.allocation.yaw_scale < 1.);
#endif
	t.rate.zero();
	t.gain_scale = 1.2;
	s.time_us += Time::period_us;
	const auto last = out.allocation_time;
	const bool due = loop.controlDue();
	assert(loop.step(s, t, out) && out.allocation_time == (due ? s.time_us : last));
	if (!due) { assert((held.realized - out.allocation.realized).norm() < 1.e-12); }
	constexpr double lag = Time::observer_hz * double(.07f);
	assert(fabs(out.axes[0].power - held.realized(0) * 5.5 * .8 / lag) < 1.e-12);
	assert(fabs(out.axes[2].power - held.realized(2) * .8 / lag) < 1.e-12);
	assert(fabs(out.vertical.force - held.collective * 10. / lag) < 1.e-10);
	s.applied = {};
	assert(!loop.step(s, t, out) && !out.allocation_time);
	s.time_us += Time::period_us;
	assert(!loop.step(s, t, out));
	assert(loop.reset() && loop.step(s, t, out));
	s.time_us += 2 * Time::period_us;
	assert(!loop.step(s, t, out));
	assert(loop.reset());
	t.throttle = -1.;
	assert(!loop.step(s, t, out));
	t.throttle = 35.;
	assert(loop.reset());
	unsigned updates{}, limited{};

	for (int i = 0; i < 8000; ++i) {
		s.time_us += Time::period_us;
		s.airborne = i > 500;
		t.pre_rp = i > 300;
		t.pre_yaw = i > 400;
		t.rate = matrix::Vector3d{sin(i * .01), cos(i * .015), 2. * sin(i * .02)};
		t.gain_scale = i < 4000 ? 1. : .7;
		s.gyro = t.rate * .7;
		assert(loop.step(s, t, out));

		if (out.allocation_time == s.time_us) {
			++updates;
#ifdef KTY_PX4_ALLOCATION
			plant.apply(s, out);
			limited += plant.clipped;
#else
			limited += out.allocation.rp_scale < 1. || out.allocation.yaw_scale < 1.;

			for (const double motor : out.allocation.rotor) {
				assert(motor >= 0. && motor <= 100.);
			}
#endif
		}
	}

	assert(updates == 8000 / Time::control_divisor);
	printf("8000 observer ticks, %u allocations, %u limited; state %zu bytes\n", updates, limited, sizeof(loop));
}
