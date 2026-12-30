#include "../QuadRateLoop.hpp"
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
