#include "../PilotModes.hpp"
#include "../RpmModel.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>
struct Snapshot {
	uint64_t timestamp{}, decoded_us{}, oldest_rpm_us{}, evidence_start_us{};
	uint32_t epoch{};
	float configured_tau{}, prediction_tau{};
};
int main()
{
	using Loop = kty::QuadRateLoop;
	using Time = kty::Timing;
	using Fit = kty::RpmModel;
	for (float base : {.04f, .07f}) {
		Snapshot m{10000000, 9999000, 9991000, 1000000, 1, base, .8f * base};
		const float fit = Fit::read(m, m.timestamp, 1, base);
		assert(fit > 0.f);
		assert(!Fit::read(m, m.timestamp, 0, base));
		assert(!Fit::read(m, m.timestamp, m.evidence_start_us + 1, base));
		assert(!Fit::read(m, m.timestamp - 1, 1, base));
		assert(!Fit::read(m, m.timestamp, 1, base * .9f));
		assert(!Fit::read(m, m.decoded_us + 10001, 1, base));
		auto bad = m;
		bad.oldest_rpm_us = bad.timestamp - 30001;
		assert(!Fit::read(bad, m.timestamp, 1, base));
		bad = m;
		bad.epoch = 0;
		assert(!Fit::read(bad, m.timestamp, 1, base));
		bad = m;
		bad.prediction_tau = NAN;
		assert(!Fit::read(bad, m.timestamp, 1, base));
		using Modes = kty::PilotModes;
		using Mode = Modes::Mode;
		for (Mode mode : {Mode::Altitude, Mode::Position, Mode::Stabilized}) {
			for (double stick : {-1., -.5, 0., Modes::neutral, 1.}) {
				Loop::Sample probe{};
				probe.idle = Modes::idleStick(mode == Mode::Stabilized, stick);
				const bool expected = mode != Mode::Stabilized || stick >= -.8;
				assert(Modes::mayReadRpm(mode, probe, true, false) == expected);
				assert(!Modes::mayReadRpm(mode, probe, false, false));
				assert(!Modes::mayReadRpm(mode, probe, true, true));
				probe.stopped = true;
				assert(!Modes::mayReadRpm(mode, probe, true, false));
				probe.stopped = false;
				probe.late_bin = true;
				assert(!Modes::mayReadRpm(mode, probe, true, false));
				probe.late_bin = false;
				probe.observer_only = true;
				assert(!Modes::mayReadRpm(mode, probe, true, false));
			}
		}

		// Exercise the actual flight detector, assisted stick semantics and both RPM gates.
		for (Mode mode : {Mode::Altitude, Mode::Position}) {
			Modes pilot;
			Modes::Nav nav{};
			nav.z = nav.xy = true;
			Loop::Sample in{};
			Loop::Trace trace{};
			in.dynamics.tau = base;
			in.cosine = in.applied.scale = 1.;
			constexpr unsigned hz = Time::observer_hz;

			for (unsigned i = 0; i < 4 * hz; ++i) {
				const double stick = i < hz ? 0. : i < 2 * hz ? .5 : i < 3 * hz ? -.75 : 0.;
				in.time_us += Time::period_us;
				in.idle = Modes::idleStick(false, stick);
				in.applied.collective = i < hz ? 0. : 40.;
				in.up_acceleration = i >= hz && i < 2 * hz ? 100. : 0.;
				nav.ad = -.01 * in.up_acceleration;
				const bool flying = pilot.airborne();
				const bool lost = i == 2 * hz + 5 || i == 3 * hz + 5;
				in.applied.missing = i == 2 * hz + 10;
				in.rpm_tau = Modes::mayReadRpm(mode, in, flying, false) && !lost ? fit : 0.f;
				assert(pilot.step(mode, {0., 0., 0., stick}, nav, in, 0., trace));
				if (i < hz) { assert(!pilot.airborne()); }
				if (i >= 2 * hz) { assert(flying && pilot.airborne()); }
				const bool use = flying && !lost && !in.applied.missing;
				assert(trace.prediction_tau == (use ? fit : base));
			}
		}

		Loop loop;
		Loop::Sample s{};
		Loop::Target t{};
		Loop::Trace out{};
		s.dynamics.tau = base;
		loop.setDynamics(s.dynamics);
		assert(loop.reset());
		s.cosine = 1.;
		s.airborne = true;
		t.throttle = 45.;
		t.gain_scale = 1.;
		s.applied.scale = 1.;
		s.applied.realized = {1., -2., 3.};
		s.applied.collective = 45.;
		double power[3]{}, drive = 0.;
		for (unsigned i = 0; i < 24; i++) {
			s.time_us += Time::period_us;
			s.rpm_tau = i % 2 ? 0.f : fit;
			if (i == 3) {
				s.rpm_tau = NAN;
			}
			if (i == 5) {
				s.rpm_tau = base * .6f;
			}
			if (i == 7) {
				s.rpm_tau = base * 1.1f;
			}
			s.airborne = i != 8;
			s.observer_only = i == 10;
			s.applied.missing = i == 12;
			assert(loop.step(s, t, out));
			const double tau = i % 2 || !s.airborne || s.observer_only || s.applied.missing ? base : fit;
			assert(out.prediction_tau == tau);
			const double alpha = 1. / Time::observer_hz / tau;
			for (int a = 0; a < 3; a++) {
				assert(fabs(power[a] - out.axes[a].power) < 1.e-10);
				if (!s.applied.missing) {
					power[a] += alpha * (s.dynamics.gain(a) * s.applied.realized(a) - power[a]);
				}
			}
			assert(fabs(drive - out.predicted_drive) < 1.e-10);
			if (!s.applied.missing) {
				drive += alpha * (s.applied.collective - drive);
			}
		}
		printf("%u Hz: R/P/Y/Z %.1f ms, revoke to %.1f ms OK\n", unsigned(Time::observer_hz),
		       double(fit) * 1000., double(base) * 1000.);
	}
}
