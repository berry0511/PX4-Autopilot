#include "../NativeAllocation.hpp"
#include "../PilotModes.hpp"
#include <cassert>
#include <cstdio>

using Loop = kty::QuadRateLoop;
using Time = kty::Timing;

int main()
{
	using Modes = kty::PilotModes;
	kty::HorizontalControl::Input stick{};
	Modes::velocityIntent(stick, M_PI_2, Modes::stick(.29), 0.);
	assert(fabs(stick.goal(1) - 19.) < 1.e-5 && fabs(stick.goal(0)) < 1.e-5);
	assert(fabs(stick.roll_limit - .05) < 1.e-9);
	Modes::velocityIntent(stick, 0., .9, .9);
	assert(fabs(stick.goal.norm() - 100.) < 1.e-6);
	assert(fabs(stick.roll_limit - sqrt(2.) * 3. * atan2(12., 980.665)) < 1.e-8);
	stick.velocity = {0., -300.};
	Modes::velocityIntent(stick, M_PI_2, .3, 0.);
	assert(fabs(stick.roll_limit - 11. * atan2(12., 980.665)) < 1.e-8);
	stick.velocity = {0., -2000.};
	Modes::velocityIntent(stick, 0., .5, -.5);
	assert(fabs(stick.roll_limit - 50. * atan2(12., 980.665)) < 1.e-8);
	puts("PASS M32 speed error in native units, floor, cap, diagonal and unchanged stick envelope");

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
	window.sent.push({100, .8, {.8, .9, 1.1}});
	window.sent.push({200, .9});
	assert(window.accept(100, 201) && fabs(window.scale - .8) < 1.e-9);
	assert(fabs(window.response(2) - 1.1) < 1.e-9);
	assert(!window.accept(100, 202) && !window.accept(200, 200));
	assert(window.accept(200, 202) && fabs(window.scale - .9) < 1.e-9);
	assert(fabs(window.response(2) - 1.) < 1.e-9);
	window.reset();
	assert(!window.accept(200, 204));

	// A constant bias must not be identified as torque gain. Corrupt,
	// unexcited, inverted or incoherent responses must not adapt.
	for (int scenario = 0; scenario < 6; ++scenario) {
		Loop::Response fit{};
		double gyro{};
		for (unsigned k = 0; k < 5 * Time::control_hz; ++k) {
			const double wave = sin(20. * k / Time::control_hz);
			const double x = scenario == 1 ? .001 : wave;
			const double y = scenario == 2 ? -x : scenario == 3 ? cos(20. * k / Time::control_hz)
					 : scenario == 4 ? 3. * x : scenario == 5 ? 1.8 * x : 1.25 * x;
			gyro += (y + .15) / Time::control_hz;
			fit.observe(gyro, x, 1.);
		}
		const double expected = scenario == 0 ? 1.25 : scenario == 5 ? 1.5 : 1.;
		assert(fabs(fit.ratio - expected) < .01);
		double prior = fit.ratio;
		fit.observe(gyro, NAN, 1.);
		assert(!fit.count && !fit.tick && fabs(fit.ratio - prior) < 1.e-9);
	}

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
