#include "../NativeAllocation.hpp"
#include <cassert>
#include <cstdio>

using Loop = kty::QuadRateLoop;
using Time = kty::Timing;

int main()
{
	Loop::Dynamics model{};
	model.gain = {2.75, 2.75, .069};
	model.physical = true;
	model.idle = .15;
	model.quadratic = 1.;
	model.tau = .01875;
	assert(fabs(model.slope(.727) - 1.305515) < 1.e-6);
	auto compensated = model;
	compensated.idle = 0.;
	compensated.inverse = 1.;
	assert(fabs(compensated.slope(.73) - 1.) < 1.e-9);

	kty::NativeAllocation::FeedbackWindow window{};
	window.sent.push({100, .8});
	window.sent.push({200, .9});
	assert(window.accept(100, 201) && fabs(window.scale - .8) < 1.e-9);
	assert(!window.accept(100, 202) && !window.accept(200, 200));
	assert(window.accept(200, 202) && fabs(window.scale - .9) < 1.e-9);
	window.reset();
	assert(!window.accept(200, 204));

	Loop loop;
	loop.setDynamics(model);
	Loop::Sample in{};
	in.cosine = 1.;
	in.airborne = in.free_flight = in.applied.interior = true;
	in.applied.collective = 73.;
	in.time_us = 1000000;
	Loop::Trace out{};
	Loop::Target t{};
	t.gain_scale = 1.;
	t.throttle = 73.;
	assert(loop.reset());
	auto tick = [&]() {
		in.applied.sample = in.time_us;
		in.time_us += Time::period_us;
		assert(loop.step(in, t, out));
		return out.effectiveness(0);
	};
	for (unsigned i = 0; i < 5 * Time::observer_hz; ++i) { tick(); }

	const double held = tick();
	assert(fabs(held / model.gain(0) - model.slope(.73)) < .01);
	in.applied.collective = 52.;
	in.free_flight = false;
	for (unsigned i = 0; i < Time::observer_hz; ++i) { assert(fabs(tick() - held) < 1.e-9); }

	in.free_flight = true;
	in.applied.interior = false;
	assert(fabs(tick() - held) < 1.e-9);
	in.applied.interior = true;
	in.applied.missing = true;
	const double prior = out.vertical.gain;
	for (unsigned i = 0; i < Time::observer_hz; ++i) {
		assert(fabs(tick() - held) < 1.e-9);
		assert(fabs(out.vertical.gain - prior) < 1.e-9);
	}
	in.applied.missing = false;
	assert(tick() < held);
	assert(loop.reset());
	in.free_flight = false;
	assert(fabs(tick() - model.gain(0) * model.slope(.5)) < 1.e-9);
	printf("PASS %u/%u: curve, stamped scale, hover adaptation, freeze, resume and reset\n",
	       Time::observer_hz, Time::control_hz);
}
