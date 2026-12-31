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
	nav.down_speed = .5;
	sample.cosine = 1.;
	double tilt{}, z{}, speed{}, drive{}, held{}, minimum{100.};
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
		if (event >= 5 && tick >= 10 * hz) {
			nav.down += 7.;
			if (edge) {
				if (event == 7) { modes.resetHorizontal(); }
				if (event == 6) {
					modes.resetVertical(nav.down, nav.vd, false);
				} else {
					modes.resetVertical(7., 0., true);
				}
				assert(modes.airborne());
			}
		}
		nav.xy = !(edge && event >= 2 && event <= 4);
		sample.observer_only = sample.late_bin = !nav.xy;
		const bool landing = event >= 3 && event <= 4 && tick >= 9 * hz;
		if (edge && landing) {
			assert(trace.horizontal.mode == kty::HorizontalControl::Command::OffboardPosition);
			nav.east = 30.;
		}
		auto guidance = nav.xy ? Modes::Guidance::Pilot : Modes::Guidance::VerticalHold;
		if (landing) { guidance = nav.xy ? Modes::Guidance::Land : Modes::Guidance::Descend; }
		if (event == 4 && tick > 10 * hz) { guidance = Modes::Guidance::Hold; }
		assert(modes.step(nav.xy ? Mode::Position : Mode::Altitude, {0., 0., 0., throttle},
				  nav, sample, M_PI_2, trace, 0, guidance));
		if (tick >= 10 * hz && trace.allocation_time == sample.time_us) {
			tilt = fmax(tilt, trace.horizontal.tilt.norm());
			minimum = fmin(minimum, trace.throttle);
		}
		if (tick == 11 * hz - 1 && event >= 3) {
			assert(modes.airborne() && minimum > 35. && tilt < 1.e-4);
			assert(fabs(speed) < 5. && z > held - 25.);
		}
		z += speed * dt + .5 * dt * dt * accel;
		speed += dt * accel;
		drive += dt / .07 * (sample.applied.collective - drive);
	}
	assert(modes.airborne() && minimum > 0. && tilt < 1.e-4);
	if (event != 3) { assert(minimum > 35.); }
	if (event == 4) {
		assert(fabs(speed) < 5. && z > held - 25.);
	} else if (event == 3) {
		assert(z < held - 10. && z > 0. && speed < -10.);
	} else {
		assert(fabs(z - held) < 2. && fabs(trace.height.trajectory.value + (event >= 5 ? 700. : 0.) - held) < 2.);
	}
	printf("hz=%d event=%d tilt=%.6f min=%.3f z=%.2f delta_z=%.2f vz_cm_s=%.3f flight=%d\n",
	       hz, event, tilt, minimum, z, z - held, speed, modes.airborne());
}

int main()
{
	for (int event = 0; event < 8; ++event) { fly(event); }
}
