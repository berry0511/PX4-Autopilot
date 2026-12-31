#include "../QuadRateLoop.hpp"
#include "PlantFeedback.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

// Scalar synthetic plant only. Mode transitions are test inputs, not a flight state machine.
int main()
{
	for (double hover : {25., 40., 55.}) {
		PlantFeedback plant;
		kty::QuadRateLoop loop;
		assert(loop.reset(true, true));
		kty::QuadRateLoop::Sample s{};
		kty::QuadRateLoop::AngleTarget t{};
		kty::QuadRateLoop::Trace out{};
		kty::HeightControl::Input in{};
		s.cosine = t.gain_scale = 1.;
		in.command = kty::HeightControl::Command::Takeoff;
		in.goal = 300.;
		double drive{}, peak{}, previous{};
		unsigned allocations{};

		for (int i = 0; i < 24000; ++i) {
			s.time_us += kty::Timing::period_us;

			if (i == kty::Timing::control_divisor) {
				in.command = kty::HeightControl::Command::Continue;
			}

			s.airborne = s.airborne || drive > hover;
			s.up_acceleration = in.acceleration = s.airborne ? 980.665 * (drive / hover - 1.) : 0.;
			in.position += in.velocity / double(kty::Timing::observer_hz) + .5 * in.acceleration / (double(kty::Timing::observer_hz) * double(kty::Timing::observer_hz));
			in.velocity += in.acceleration / double(kty::Timing::observer_hz);
			peak = fmax(peak, in.position);

			if (i == 12000) {
				in.command = kty::HeightControl::Command::Position;
				in.goal = 150.;
			}

			assert(loop.stepAngles(s, t, out, &in));

			if (out.allocation_time == s.time_us) {
				++allocations;

				if (!s.airborne) {
					assert(fabs(out.height.throttle - previous - 20. * kty::Timing::control_dt) < 1.e-10);
				}

			} else {
				assert(out.allocation.collective == previous);
			}

			previous = plant.apply(s, out).collective;
			drive += (previous - drive) / (double(kty::Timing::observer_hz) * static_cast<double>(.07f));
		}

		printf("hover %.0f peak %.3f cm end %.3f cm speed %.3f cm/s allocations %u\n", hover, peak, in.position, in.velocity, allocations);
		assert(allocations == 24000 / kty::Timing::control_divisor && fabs(peak - 300.) < 5. && fabs(in.position - 150.) < 1. && fabs(in.velocity) < 1.);
		s.time_us += kty::Timing::period_us;
		assert(!loop.stepAngles(s, t, out) && !out.allocation_time);
		assert(!loop.stepAngles(s, t, out, &in));
		assert(loop.reset(true, true));
		s.airborne = false;
		assert(loop.stepAngles(s, t, out, &in));
		s.time_us += kty::Timing::period_us;
		in.velocity = NAN;
		assert(!loop.stepAngles(s, t, out, &in) && !out.allocation_time);
	}
}
