#include "../PilotModes.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

int main()
{
	using Modes = kty::PilotModes;
	using Loop = kty::QuadRateLoop;
	Modes m;
	// The default-config KTY airframe uses MAX spans, not a renormalized
	// post-deadband stick. A saved parameter replaces each span separately.
	m.setPilotRates(5.f, 4.f, 90.f);
	assert(fabs(m.climbGoal(1.) - 450.) < 1.e-5 && fabs(m.climbGoal(-1.) + 360.) < 1.e-5);
	assert(m.climbGoal(Modes::neutral) == 0. && m.climbGoal(-Modes::neutral) == 0.);
	assert(fabs(m.yawGoal(-1.) - M_PI_2) < 1.e-8);
	m.setPilotRates(3.f, 1.5f, 60.f);
	m.setPilotRates(NAN, -1.f, INFINITY);
	assert(fabs(m.climbGoal(.5) - 120.) < 1.e-5 && fabs(m.climbGoal(-.5) + 60.) < 1.e-5);
	assert(fabs(m.yawGoal(.5) + M_PI / 6.) < 1.e-8);
	m.setPilotRates(8.f, 4.f, 0.f);
	assert(fabs(m.climbGoal(1.) - 720.) < 1.e-5 && m.yawGoal(1.) == 0.);
	for (auto mode : {Modes::Mode::Altitude, Modes::Mode::Position}) {
		Modes::Nav input{};
		input.z = input.xy = true;
		Loop::Sample sample{};
		sample.cosine = 1.;
		Loop::Trace request{};
		for (unsigned i = 1; i <= kty::Timing::control_divisor; ++i) {
			sample.time_us = 1000000 + i * kty::Timing::period_us;
			assert(m.step(mode, {0., 0., 0., 1.}, input, sample, 0., request));
		}
		assert(request.allocation_time == sample.time_us && fabs(m.allocationDown() + 7.2) < 1.e-5);
		m.clear();
	}
	m.setPilotRates(5.f, 4.f, 90.f);
	Loop::Trace trace{};
	Loop::Sample s{};
	s.cosine = 1.;
	Modes::Nav nav{};
	uint64_t t = 1000000;

	for (auto mode : {Modes::Mode::Stabilized, Modes::Mode::Altitude, Modes::Mode::Position}) {
		nav.xy = mode == Modes::Mode::Position;
		nav.z = mode != Modes::Mode::Stabilized;
		nav.down = -2.;
		double peak[4]{};
		int updates = 0;

		for (int i = 0; i < 8000; ++i) {
			s.time_us = t += kty::Timing::period_us;
			s.airborne = i >= 100;
			const double wave = sin(i * .007);
			s.gyro = {.03 * wave, .04 * wave, -.05 * wave};
			s.up_acceleration = 30. * wave;
			nav.ad = -.3 * wave;
			assert(m.step(mode, {.0, .0, .0, .0}, nav, s, 0., trace));

			for (int j = 0; j < 3; ++j) {
				peak[j] = fmax(peak[j], fabs(trace.axes[j].disturbance));
			}

			peak[3] = fmax(peak[3], fabs(trace.vertical.acceleration));

			if (trace.allocation_time == t) {
				++updates;
				assert(std::isfinite(trace.allocation.collective));

				if (mode == Modes::Mode::Stabilized) {
					assert(trace.height.throttle == 0.);
					assert(std::isnan(m.allocationDown()));
				} else {
					assert(m.allocationDown() == 0.f);
				}
			}
		}

		assert(updates == 8000 / kty::Timing::control_divisor);

		for (double value : peak) { assert(std::isfinite(value) && value > 1.e-6); }

		printf("mode=%d ticks=8000 allocations=%d ESO peaks %g %g %g %g\n", int(mode), updates, peak[0], peak[1], peak[2], peak[3]);
		s.time_us = t += 2 * kty::Timing::period_us;
		assert(!m.step(mode, {}, nav, s, 0., trace));
		assert(!trace.allocation_time);
		assert(std::isnan(m.allocationDown()));
	}

	nav = {};
	s.airborne = false;
	s.time_us = t += kty::Timing::period_us;
	assert(!m.step(Modes::Mode::Altitude, {}, nav, s, 0., trace));
	nav.z = true;
	assert(!m.step(Modes::Mode::Position, {}, nav, s, 0., trace));
	assert(!m.step(Modes::Mode::Stabilized, {NAN, 0., 0., 0.}, nav, s, 0., trace));

	Loop::Target target{};
	Loop::Trace zero{};
	Loop::Trace disturbed{};

	for (int j = 0; j < 3; ++j) { disturbed.axes[j].filtered = 1.; }

	assert((Loop::demand(target, disturbed.axes, {}, 1., {}) - Loop::demand(target, zero.axes, {}, 1., {})).norm() == 0.);
	target.pre_rp = target.pre_yaw = true;
	const auto diff = Loop::demand(target, disturbed.axes, {}, 1., {}) - Loop::demand(target, zero.axes, {}, 1., {});
	assert(diff(0) < 0. && diff(1) < 0. && diff(2) < 0.);
	puts("PASS timing, unavailable inputs, compensation off/on");
}
