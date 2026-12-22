#include "../QuadRateLoop.hpp"
#include <cassert>
#include <cstdio>

using Loop = kty::QuadRateLoop;
using Time = kty::Timing;

int main()
{
	Loop loop;
	assert(loop.reset(true, true));
	Loop::Sample sample{};
	Loop::Trace out{};
	Loop::AngleTarget target{};
	kty::HeightControl::Input input{};
	sample.cosine = target.gain_scale = 1.;
	input.command = kty::HeightControl::Command::Takeoff;
	input.goal = 250.;
	double previous = 0.;
	unsigned gaps = 0;

	for (unsigned i = 1; i <= Time::observer_hz * 2; ++i) {
		sample.time_us = 1000000 + i * Time::period_us;
		sample.applied.missing = i > Time::observer_hz && i <= Time::observer_hz + 4 * Time::control_divisor;
		sample.applied.collective = sample.applied.missing ? 0. : previous;
		assert(loop.stepAngles(sample, target, out, &input));

		if (out.allocation_time == sample.time_us) {
			input.command = kty::HeightControl::Command::Continue;
			if (sample.applied.missing) {
				++gaps;
				assert(previous > 19. && fabs(previous - out.throttle) < 1.e-6);
			}
			assert(out.throttle - previous <= 20. / Time::control_hz + 1.e-6);
			previous = out.throttle;
		}
	}
	assert(gaps == 4 && previous > 39.);
	printf("PASS %u Hz takeoff: four missing allocations held; no zero or catch-up\n", Time::control_hz);
}
