#include "../PilotModes.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

using Loop = kty::QuadRateLoop;
using Time = kty::Timing;

static void reject()
{
	Loop loop;
	assert(loop.reset(true, true));
	Loop::Sample s{};
	Loop::Trace out{};
	Loop::AngleTarget target{};
	kty::HeightControl::Input h{};
	h.command = kty::HeightControl::Command::Velocity;
	h.goal = 100.;
	s.cosine = target.gain_scale = 1.;
	double published = 0.;
	for (unsigned i = 1; i <= 7 * Time::control_divisor; ++i) {
		s.time_us = 1000000 + i * Time::period_us;
		s.applied.missing = i > 5 * Time::control_divisor && i <= 6 * Time::control_divisor;
		s.applied.collective = s.applied.missing ? 0. : published;
		assert(loop.stepAngles(s, target, out, &h));
		if (i % Time::control_divisor) {
			if (s.applied.missing) { assert(!out.allocation_time); }
			continue;
		}
		assert(out.allocation_time == s.time_us);
		assert(fabs(out.throttle - published - (s.applied.missing ? 0. : 20. / Time::control_hz)) < 1.e-6);
		if (i == 5 * Time::control_divisor) {
			loop.rejectCandidate(published);
			loop.reanchor(published); // missed periodic wake while the allocator is silent
		} else {
			published = out.throttle;
		}
	}
	printf("PASS %u Hz rejected step then missing allocation holds published thrust only\n", Time::control_hz);
}

// At 800 Hz the fifth history packet can overwrite the first before
// progress expires. Seven elapsed slots leave just one before expiry.
static void resumeBoundary()
{
	for (unsigned lost = 5; lost <= 8; ++lost) {
		Loop loop;
		assert(loop.reset(true, true));
		Loop::Sample s{};
		Loop::Trace out{};
		Loop::AngleTarget target{};
		kty::HeightControl::Input h{};
		h.command = kty::HeightControl::Command::Velocity;
		s.cosine = target.gain_scale = 1.;
		s.time_us = 1000000;
		for (unsigned i = 0; i < Time::control_divisor; ++i) {
			s.time_us += Time::period_us;
			assert(loop.stepAngles(s, target, out, &h));
		}
		assert(out.allocation_time == s.time_us);
		loop.resumeAirborne(out.throttle);
		s.time_us += lost * Time::period_us;
		s.applied.missing = true;
		assert(loop.stepAngles(s, target, out, &h));
		assert(out.allocation_time == s.time_us);
		s.time_us += Time::period_us;
		assert(loop.stepAngles(s, target, out, &h));
		assert((out.allocation_time == s.time_us) == (Time::control_divisor == 1));
	}
	printf("PASS %u Hz resume phase and no catch-up\n", Time::observer_hz);
}

// sess152: even a genuine XY relock coincident with a missing reply
// must neither advance nor zero a continuing vertical launch.
static void relockRamp()
{
	using Modes = kty::PilotModes;
	Modes modes;
	Modes::Nav nav{};
	nav.xy = nav.z = true;
	Loop::Sample s{};
	Loop::Trace trace{};
	s.cosine = 1.;
	double sent = 0.;
	unsigned held = 0;

	for (unsigned i = 1; i <= 2 * Time::observer_hz; ++i) {
		s.time_us += Time::period_us;
		const bool cancel = i > 2 * Time::observer_hz - Time::control_divisor;
		s.idle = cancel;
		s.applied.missing = cancel || i % (Time::observer_hz / 10) == 0;
		s.applied.collective = s.applied.missing ? 0. : sent;
		modes.resetHorizontal();
		if (s.applied.missing) { modes.missingPilotRamp(!cancel, sent); }
		assert(modes.step(Modes::Mode::Position, {0., 0., 0., cancel ? 0. : .55}, nav, s, 0., trace));

		if (trace.allocation_time != s.time_us) { continue; }

		if (cancel) {
			assert(sent > 38. && fabs(trace.throttle) < 1.e-8 && trace.request.norm() < 1.e-8);
		} else {
			const double increment = s.applied.missing ? 0. : 20. / Time::control_hz;
			assert(fabs(trace.throttle - sent - increment) < 1.e-6);
			if (s.applied.missing) { ++held; }
		}

		sent = trace.throttle;
	}

	assert(held == 19 && fabs(sent) < 1.e-8);
	printf("PASS %u Hz XY resets + 19 missing replies + idle cancellation\n", Time::observer_hz);
}

// XY resets between two control outputs must not transfer an old RC
// source's ramp to the new source on a missing allocation.
static void switchSource()
{
	using Modes = kty::PilotModes;
	for (const bool changed : {false, true}) {
		Modes modes;
		Modes::Nav nav{};
		nav.xy = nav.z = true;
		Loop::Sample s{};
		Loop::Trace tr{};
		s.cosine = 1.;
		double sent = 0.;
		const unsigned last = 101 * Time::control_divisor;

		for (unsigned i = 1; i <= last; ++i) {
			s.time_us += Time::period_us;
			if (i == last - Time::control_divisor + 1) { modes.resetHorizontal(); }
			s.applied.missing = i == last;
			s.applied.collective = s.applied.missing ? 0. : sent;
			if (s.applied.missing) { modes.missingPilotRamp(!changed, sent); }
			assert(modes.step(Modes::Mode::Position, {0., 0., 0., .55}, nav, s, 0., tr));
			if (i == last) {
				assert(tr.allocation_time == s.time_us && sent > 4.);
				assert(fabs(tr.throttle - (changed ? 0. : sent)) < 1.e-6);
			}
			if (tr.allocation_time == s.time_us) { sent = tr.throttle; }
		}
	}
	printf("PASS %u Hz relock before feedback gap: valid ramp only, no cross-source hold\n", Time::observer_hz);
}

static void takeoff(bool limited)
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

			if (limited && i == Time::observer_hz) {
				assert(out.throttle > 19.);
				out.throttle = 12.;
				loop.retainResolvedCommand(out);
			}

			if (sample.applied.missing) {
				++gaps;
				assert(previous > 11. && fabs(previous - out.throttle) < 1.e-6);
				if (limited) { assert(fabs(previous - 12.) < 1.e-6); }
			}
			assert(out.throttle - previous <= 20. / Time::control_hz + 1.e-6);
			previous = out.throttle;
		}
	}
	assert(gaps == 4 && previous > (limited ? 31. : 39.));
	printf("PASS %u Hz takeoff limited=%d: four missing allocations held; no zero or catch-up\n", Time::control_hz, int(limited));
}

static void retry()
{
	using Modes = kty::PilotModes;
	using G = Modes::Guidance;
	Modes modes;
	Modes::Nav nav{};
	nav.z = nav.takeoff_selected = true;
	Loop::Trace out{};
	Loop::Sample s{};
	s.cosine = 1.;
	s.time_us = 1000000;
	auto run = [&](G g, uint64_t target) {
		nav.takeoff_stamp = target;
		nav.xy = g != G::VerticalHold;
		for (unsigned i = 0; i < Time::control_divisor; ++i) {
			s.time_us += Time::period_us;
			assert(modes.step(nav.xy ? Modes::Mode::Position : Modes::Mode::Altitude,
					  {}, nav, s, 0., out, 0, g, 50.));
		}
		assert(out.allocation_time == s.time_us);
		return modes.heightCommand();
	};
	using Cmd = kty::HeightControl::Command;
	assert(run(G::Takeoff, 1000000) == Cmd::Takeoff);
	run(G::VerticalHold, 0);
	const auto lost = s.time_us;
	run(G::Hold, 0);
	assert(run(G::Takeoff, 1000000) != Cmd::Takeoff);
	assert(run(G::Takeoff, 1000001) != Cmd::Takeoff);
	assert(run(G::Takeoff, lost + 1) == Cmd::Takeoff);
	run(G::VerticalHold, 0);
	const auto during_loss = s.time_us + 1;
	run(G::VerticalHold, 0);
	assert(!modes.acceptsGroundTarget(lost + 1));
	assert(modes.acceptsGroundTarget(during_loss));
	assert(run(G::Takeoff, during_loss) == Cmd::Takeoff);
	// Loss of a usable altitude datum or Navigator target, with XY intact.
	run(G::Hold, 0);
	assert(run(G::Takeoff, during_loss) != Cmd::Takeoff);
	const auto prior = s.time_us;
	assert(run(G::Takeoff, prior) == Cmd::Takeoff);
	// Drain two observations before the next step. A recovered tail
	// cannot hide a loss, nor can a second loss move the cutoff.
	struct Local {
		bool xy_valid{true}, v_xy_valid{true}, z_valid{true}, v_z_valid{true}, z_global{true};
	};
	for (bool recovered : {true, false}) {
		const auto first = s.time_us + 1;
		const auto newer = first + 500;
		modes.checkGroundHistory(first, Local{false});
		modes.checkGroundHistory(first + 1250, Local{recovered});
		assert(!modes.acceptsGroundTarget(prior));
		assert(!modes.acceptsGroundTarget(first));
		assert(modes.acceptsGroundTarget(newer));
		assert(run(G::Takeoff, newer) == Cmd::Takeoff);
	}
	// The loss arrived before a new target but was processed later.
	s.time_us += Time::period_us;
	s.measurement = s.time_us - 1000;
	s.observer_only = s.late_bin = true;
	nav.xy = false;
	nav.takeoff_stamp = 0;
	assert(modes.step(Modes::Mode::Altitude, {}, nav, s, 0., out, 0, G::VerticalHold));
	assert(!modes.acceptsGroundTarget(prior));
	assert(modes.acceptsGroundTarget(s.measurement + 500));
	s.observer_only = s.late_bin = false;
	s.measurement = 0;
	modes.clear();
	assert(run(G::Takeoff, s.time_us - 500) == Cmd::Takeoff);
	// Local Z outage exits before step(). Same-arm observer resets
	// must not forget this interruption, even after a reanchor.
	modes.interruptGroundRamp(s.time_us);
	modes.reanchor();
	assert(!modes.acceptsGroundTarget(prior));
	modes.clear();
	assert(run(G::Takeoff, prior) != Cmd::Takeoff);
	const auto fresh = s.time_us;
	assert(run(G::Takeoff, fresh) == Cmd::Takeoff);
	modes.clear();
	assert(!modes.acceptsGroundTarget(fresh));
	assert(run(G::Takeoff, fresh) != Cmd::Takeoff);
	assert(run(G::Takeoff, s.time_us) == Cmd::Takeoff);
	run(G::VerticalHold, 0);
	modes.clear();
	assert(!modes.acceptsGroundTarget(fresh));
	modes.newArm();
	assert(modes.acceptsGroundTarget(fresh)); // outer PX4 epoch check is independent
}

int main()
{
	retry();
	switchSource();
	relockRamp();
	resumeBoundary();
	reject();
	takeoff(false);
	takeoff(true);
}
