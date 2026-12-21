#include "../QuadRateLoop.hpp"
#include <cassert>
#include <cstdio>

int main()
{
	using T = kty::Timing;
	kty::RateSpectrum spec;
	kty::RateSpectrum::Basis basis;
	kty::QuadRateLoop loop;
	kty::QuadRateLoop::Sample sample{};
	kty::QuadRateLoop::Target command{};
	kty::QuadRateLoop::Trace trace{};
	command.gain_scale = 1.;
	command.throttle = 40.;
	sample.cosine = 1.;
	assert(loop.reset());
	unsigned calls{};

	for (unsigned i = 1; i <= 10 * T::observer_hz; ++i) {
		const double phase = 2. * M_PI * 50. * i / T::observer_hz;
		assert(spec.update(basis, sin(phase), T::observer_hz, 1.));
		sample.time_us = i * T::period_us;
		sample.gyro = {.01 * sin(phase), .005 * cos(phase), .001};
		const bool due = loop.controlDue();
		assert(loop.step(sample, command, trace));
		assert(due == (trace.allocation_time == sample.time_us));
		assert(trace.request.isAllFinite() && std::isfinite(trace.vertical.hover));
		calls += due;
	}

	assert(calls == 10 * T::control_hz);
	assert(fabs(spec.band(0).center - 50.) < .01);
	sample.time_us += 2 * T::period_us;
	assert(!loop.step(sample, command, trace));
	assert(loop.reset() && loop.step(sample, command, trace));
	printf("PASS observer %u Hz, control %u Hz: %u commands in 10 s; 50 Hz tracked, gap rejected and reset\n",
	       T::observer_hz, T::control_hz, calls);
}
