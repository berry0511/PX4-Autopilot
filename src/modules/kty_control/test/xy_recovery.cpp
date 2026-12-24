#include "../PilotModes.hpp"
#include <cassert>
#include <cstdio>
using Modes = kty::PilotModes;
using Mode = Modes::Mode;
using Loop = kty::QuadRateLoop;

// One-axis vertical plant, unity collective feedback. No PX4 scheduler.
static void fly(int event)
{
	Modes modes;
	Loop::Sample sample{};
	Loop::Trace trace{};
	Modes::Nav nav{};
	nav.xy = nav.z = true;
	sample.cosine = 1.;
	double z{}, speed{}, drive{}, held{}, minimum{100.};
	constexpr int hz = kty::Timing::observer_hz;
	constexpr double dt = 1. / hz;
	for (int tick = 0; tick < 12 * hz; ++tick) {
		sample.time_us += kty::Timing::period_us;
		if (trace.allocation_time) { sample.applied.collective = trace.throttle; }
		const double throttle = tick >= 2 * hz && tick < 7 * hz ? .5 : 0.;
		sample.idle = Modes::idleStick(false, throttle);
		const double accel = z > 0. || drive > 40. ? 980.665 * (drive / 40. - 1.) : 0.;
		sample.up_acceleration = accel;
		nav.down = -.01 * z;
		nav.vd = -.01 * speed;
		nav.ad = -.01 * accel;
		const bool edge = tick == 10 * hz;
		if (edge) {
			assert(modes.airborne() && z > 50.);
			held = z;
			if (event == 1) {
				modes.resetHorizontal();
				nav.east = 30.;
			}
		}
		nav.xy = !(edge && event == 2);
		sample.observer_only = sample.late_bin = !nav.xy;
		const auto guidance = nav.xy ? Modes::Guidance::Pilot : Modes::Guidance::VerticalHold;
		assert(modes.step(nav.xy ? Mode::Position : Mode::Altitude, {0., 0., 0., throttle},
				  nav, sample, M_PI_2, trace, 0, guidance));
		if (tick >= 10 * hz && trace.allocation_time == sample.time_us) {
			minimum = fmin(minimum, trace.throttle);
		}
		z += speed * dt + .5 * dt * dt * accel;
		speed += dt * accel;
		drive += dt / .07 * (sample.applied.collective - drive);
	}
	assert(modes.airborne() && minimum > 35. && fabs(z - held) < 2.);
	assert(fabs(trace.height.trajectory.value - held) < 2.);
	if (event == 1) { assert(trace.horizontal.tilt.norm() < 1.e-4); }
	printf("Hz=%d event=%d held_cm=%.3f final_cm=%.3f goal_cm=%.3f min=%.3f air=%d\n",
	       hz, event, held, z, trace.height.trajectory.value, minimum, modes.airborne());
}

int main()
{
	for (int event = 0; event < 3; ++event) { fly(event); }
}
