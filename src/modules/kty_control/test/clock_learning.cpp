// Synthetic local drive/gyro pair, not a vehicle model or a flight replay.
#include "ObserverClock.hpp"
#include "QuadRateLoop.hpp"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <initializer_list>
#include <uORB/topics/kty_control_history.h>
using L = kty::QuadRateLoop;
using C = kty::ObserverClock;
using T = kty::Timing;
static void run(int delay, int phase, bool loss, bool drive, bool schedule = false)
{
	constexpr uint64_t b = 1000000;
	L loop;
	L::Dynamics cfg{};
	cfg.physical = true;
	cfg.tau = .02;
	cfg.gain = {1., 1., 1.};
	loop.setDynamics(cfg);
	assert(loop.reset());
	L::Trace out{};
	L::Target target{};
	target.throttle = 73;
	target.gain_scale = 1.;
	C c;
	L::Applied last{}, earlier{};
	uint64_t prev = b, n = 1, sent = 0, observed = 0, gyro = 0;
	double rate = 0., power = 0., ratio = 1.;

	bool pause = false;
	for (uint64_t t = b + phase; t < b + phase + 6000000; t += C::period) {
		assert(c.due(t));
		while (true) {
			const uint64_t g = b + n * (T::observer_hz == 800 ? 1498 : 4000);
			const uint64_t a = T::observer_hz == 800 ? b + ((g - b + 617) / 1234) * 1234 : g;
			uint64_t arrived = std::max(a, g) + delay;
			if (arrived > t)
				break;
			kty_control_history_s p{};
			p.epoch = b;
			p.imu.timestamp_sample = g;
			p.accel_end = a;
			p.imu.delta_angle_dt = T::observer_hz == 800 ? 1498 : 4000;
			p.imu.delta_velocity_dt = a - prev;
			prev = a;
			p.imu.timestamp = p.timestamp = arrived;
			assert(c.accept(p, t));
			++n;
		}
		if (!c.valid(t)) {
			pause = true;
			continue;
		}
		if (pause) {
			loop.reanchor(73., true);
			pause = false;
		}
		L::Sample s{};
		s.time_us = t;
		s.cosine = 1.;
		s.airborne = s.free_flight = true;
		s.measurement = b + (n - 1) * (T::observer_hz == 800 ? 1498 : 4000);
		s.accel_end = prev;
		s.late_bin = s.observer_only = !c.eligible(t, sent);
		s.applied = last;
		if (!loss && last.sample && t - last.sample <= 2 * C::period * T::control_divisor)
			s.learning = &last;
		if (!last.sample || t - last.sample > C::period * T::control_divisor || loss)
			s.applied.missing = true;
		const auto &effective = last.completed < s.measurement ? last : earlier;
		if (effective.sample && effective.completed < s.measurement && effective.sample > observed) {
			double dt = observed ? (s.measurement - gyro) * 1e-6 : T::control_dt;
			if (dt > 0 && dt < .012) {
				power += (-expm1(-dt / cfg.tau)) * (effective.environment * effective.realized(0) - power);
				rate += power * dt * 1.15;
			}
			observed = effective.sample;
			gyro = s.measurement;
		}
		s.gyro(0) = rate;

		// Rapidly change the environment across the feedback delay.
		target.gain_scale = schedule ? ((n % 2) ? 1.55 : 1.25) : 1.;
		assert(loop.step(s, target, out));
		if (out.allocation_time == t) {
			ratio = out.response(0);
			earlier = last;
			assert(fabs(out.environment - target.gain_scale) < 1.e-9);
			last.environment = out.environment;
			last.previous = last.sample;
			last.sample = t;
			last.completed = t + 250;
			last.interior = true;
			last.collective = 73.;
			last.realized(0) = drive ? sin((t - b) * 1.e-6 * 32.) * 1.5 : 0.;
			sent = c.evidence();
		}
	}
	if (loss || !drive)
		assert(fabs(ratio - 1.) < 1e-8);
	else
		assert(ratio > 1.1 && ratio < 1.2);
}
int main()
{
	for (int delay : {300, 800, 950})
		for (int p = 0; p < int(C::period); p += 50)
			run(delay, p, false, true);
	run(300, 100, false, true, true);
	run(300, 100, true, true);
	run(300, 100, false, false);
	printf("PASS %u Hz: %u synthetic phase/delay combinations, absent and unexcited feedback\n", T::observer_hz,
	       unsigned(C::period / 50) * 3);
}
