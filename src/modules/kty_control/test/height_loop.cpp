#include "../QuadRateLoop.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

// Scalar synthetic plant only. Mode transitions are test inputs, not a flight state machine.
int main()
{
	for (double hover : {25., 40., 55.}) {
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
			s.time_us += 1250;

			if (i == 2) {
				in.command = kty::HeightControl::Command::Continue;
			}

			s.airborne = s.airborne || drive > hover;
			s.up_acceleration = in.acceleration = s.airborne ? 980.665 * (drive / hover - 1.) : 0.;
			in.position += in.velocity / 800. + .5 * in.acceleration / (800. * 800.);
			in.velocity += in.acceleration / 800.;
			peak = fmax(peak, in.position);

			if (i == 12000) {
				in.command = kty::HeightControl::Command::Position;
				in.goal = 150.;
			}

			assert(loop.stepAngles(s, t, out, &in));

			if (out.allocation_time == s.time_us) {
				++allocations;

				if (!s.airborne) {
					assert(fabs(out.height.throttle - previous - .05) < 1.e-10);
				}

			} else {
				assert(out.allocation.collective == previous);
			}

			previous = out.allocation.collective;
			drive += (previous - drive) / (800. * static_cast<double>(.07f));
		}

		printf("hover %.0f peak %.3f cm end %.3f cm speed %.3f cm/s allocations %u\n", hover, peak, in.position, in.velocity, allocations);
		assert(allocations == 12000 && fabs(peak - 300.) < 5. && fabs(in.position - 150.) < 1. && fabs(in.velocity) < 1.);
		s.time_us += 1250;
		assert(!loop.stepAngles(s, t, out) && !out.allocation_time);
		assert(!loop.stepAngles(s, t, out, &in));
		assert(loop.reset(true, true));
		s.airborne = false;
		assert(loop.stepAngles(s, t, out, &in));
		s.time_us += 1250;
		in.velocity = NAN;
		assert(!loop.stepAngles(s, t, out, &in) && !out.allocation_time);
	}
}
