#include "../NativeAllocation.hpp"
#include "../PilotModes.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

using Loop = kty::QuadRateLoop;
using Time = kty::Timing;

int main()
{
	using Dynamics = Loop::Dynamics;
	Dynamics ref{};
	assert(ref.gain(0) == 5.5 && ref.gain(1) == 5.5 && ref.gain(2) == 1.);
	assert(ref.setReference(6.5f, 5.f, 1.25f));
	for (float bad : {0.f, -.1f, .099f, 100.1f, NAN, INFINITY}) {
		assert(!ref.setReference(bad, 6.f, 2.f));
		assert(!ref.setReference(6.f, bad, 2.f));
		assert(!ref.setReference(6.f, 6.f, bad));
		assert(ref.gain(0) == 6.5 && ref.gain(1) == 5. && ref.gain(2) == 1.25);
	}
	assert(ref.setReference(.1f, 100.f, 1.f));
	ref.physical = true;
	assert(!ref.setReference(5.5f, 5.5f, 1.f));
	puts("PASS independent reference b: defaults, invalid inputs, atomicity and physical exclusion");

	assert(Dynamics::validInertia(.024, .024, .044));
	assert(Dynamics::validInertia(.03, .02, .05));
	assert(!Dynamics::validInertia(.03, 0., .05));
	assert(!Dynamics::validInertia(.01, .01, .05));
	assert(!Dynamics::validInertia(NAN, .012, .015));
	puts("PASS inertia consistency: physical, planar, partial, impossible, invalid");

	for (double tau : {.04, .07}) {
		Dynamics baseline{};
		baseline.tau = tau;
		if (tau == .04) { assert(baseline.setReference(6.5f, 5.f, 1.25f)); }
		Loop reference;
		reference.setDynamics(baseline);
		assert(reference.reset());
		Loop::Sample data{};
		data.time_us = 1000000;
		data.cosine = 1.;
		data.applied.collective = 40.;
		data.applied.realized = {1., 1., 1.};
		Loop::Target demand{};
		demand.gain_scale = 1.;
		demand.throttle = 40.;
		Loop::Trace trace{};
		assert(reference.step(data, demand, trace));
		data.time_us += Time::period_us;
		assert(reference.step(data, demand, trace));
		const double alpha = 1. / (Time::observer_hz * tau);
		assert(fabs(trace.vertical.force / trace.vertical.gain - 40. * alpha) < 1.e-8);
		for (int i = 0; i < 3; ++i) {
			assert(fabs(trace.axes[i].power / baseline.gain(i) - (i == 2 ? 1. : alpha)) < 1.e-8);
		}
	}
	puts("PASS reference: roll/pitch/vertical share motor lag, yaw retains one tick");

	// Compare height inversion on both sides of an XY assistance change.
	for (double lag : {.04, .07}) {
		Loop control;
		Dynamics cfg{};
		cfg.tau = lag;
		control.setDynamics(cfg);
		assert(control.reset(true, true));
		Loop::Sample s{};
		s.cosine = 1.;
		s.applied.collective = 40.;
		Loop::AngleTarget goal{};
		goal.gain_scale = 1.;
		Loop::Trace tr{};
		kty::HeightControl ref{}, other{};
		kty::HeightControl::Input h{};
		kty::HorizontalControl::Input xy{};
		h.command = kty::HeightControl::Command::Velocity;
		h.goal = 30.;
		bool different[2]{};
		for (unsigned i = 0; i < 100; ++i) {
			const bool position = i >= 50;
			if (i == 50) { control.assist(true, true, 0., 0., {}); }
			s.airborne = i >= 2;
			for (unsigned k = 0; k < Time::control_divisor; ++k) {
				s.time_us += Time::period_us;
				assert(control.stepAngles(s, goal, tr, &h, position ? &xy : nullptr));
			}
			kty::HeightControl::Output expected{}, wrong{};
			assert(ref.advance(h, tr.vertical, 1., s.airborne, 40., lag, expected));
			assert(other.advance(h, tr.vertical, 1., s.airborne, 40., .07, wrong));
			assert(fabs(tr.height.throttle - expected.throttle) < 1.e-9);
			different[position] |= fabs(wrong.throttle - expected.throttle) > 1.e-5;
		}
		assert(lag > .06 || (different[0] && different[1]));
	}
	puts("PASS height inverse uses selected lag before and after XY assistance");

	using Modes = kty::PilotModes;
	kty::HorizontalControl::Input stick{};
	Modes::velocityIntent(stick, M_PI_2, Modes::stick(.29), 0., 100.);
	assert(fabs(stick.goal(1) - 19.) < 1.e-5 && fabs(stick.goal(0)) < 1.e-5);
	assert(fabs(stick.roll_limit - 9.5 * atan2(12., 980.665)) < 1.e-8);
	Modes::velocityIntent(stick, 0., .9, .9, 100.);
	assert(fabs(stick.goal.norm() - 100.) < 1.e-6);
	assert(fabs(stick.roll_limit - 50. * atan2(12., 980.665)) < 1.e-8);
	stick.velocity = {0., 29.};
	Modes::velocityIntent(stick, M_PI_2, .3, 0., 100.);
	assert(fabs(stick.roll_limit - .05) < 1.e-9);
	stick.velocity = {0., 8.};
	Modes::velocityIntent(stick, M_PI_2, .3, 0., 100.);
	assert(fabs(stick.roll_limit - 11. * atan2(12., 980.665)) < 1.e-8);
	stick.velocity = {0., -2000.};
	Modes::velocityIntent(stick, 0., .5, -.5, 100.);
	assert(fabs(stick.roll_limit - 50. * atan2(12., 980.665)) < 1.e-8);
	puts("PASS M32 speed error in native units, floor, cap, diagonal and unchanged stick envelope");

	using H = kty::HorizontalControl;
	using V = matrix::Vector2<double>;
	for (double yaw : {0., M_PI_2, -M_PI_2, M_PI}) {
		for (V body : {V{1., 0.}, V{0., -1.}, V{-.6, .8}}) {
			H::Input cmd{};
			Modes::velocityIntent(cmd, yaw, .2 * body(0), -.2 * body(1), 100.);
			const V area = V{-body(1), body(0)} * (10. / 980.665);
			auto run = [&](const V &a) {
				H ctl{};
				H::Output out{};
				assert(ctl.advance(cmd, true, yaw, 0., out, a));
				return out.acceleration;
			};
			const V base = run({});
			const V reduced = run(area);
			assert(fabs(reduced.norm() - 600. * tanh(40. / 600.)) < 1.e-8);
			assert(reduced.dot(base) > 0. && reduced.norm() < base.norm());
			assert((run(-area) - base).norm() < 1.e-8);
			assert((run(body) - base).norm() < 1.e-8);
			assert(run(area * 100.).norm() < 1.e-8);
			cmd.pilot_velocity = false;
			assert((run(area) - base).norm() < 1.e-8);
			cmd.pilot_velocity = true;
			cmd.velocity = cmd.goal;
			assert(run(area).norm() < 1.e-8);
			cmd.command = H::Command::Lock;
			assert((run(area) - run({})).norm() < 1.e-8);
		}
	}
	puts("PASS pilot-only leveling projection, sign, yaw, diagonal, cap, lock and zero error");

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

	// Alternating 18/22 ms blocks must not turn a steady disturbance
	// into apparent excitation. Real changes must still identify gain.
	for (bool varying : {false, true}) {
		Loop::Response fit{};
		double rate{};
		constexpr unsigned block = Time::control_hz / 50;
		for (unsigned k = 0; k < 6 * Time::control_hz; ++k) {
			const double dt = (k / block % 2 ? .018 : .022) / block;
			const double drive = varying ? sin(17. * k / Time::control_hz) : 1.5;
			rate += (drive * (varying ? 1.15 : 1.) + .45) * dt;
			fit.observe(rate, drive, 1., dt);
		}
		assert(fabs(fit.ratio - (varying ? 1.15 : 1.)) < .002);
		const double held = fit.ratio;
		fit.observe(rate, 1., 1., 0.);
		assert(!fit.tick && !fit.count && !fit.duration && fit.target == held);
		for (unsigned k = 0; k < Time::control_hz; ++k) {
			fit.observe(rate + 10., 0., 1.);
			assert(fit.ratio == held);
		}
	}
	puts("PASS jitter: constant input rejected, coherent drive learned, gap holds non-unit ratio");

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
