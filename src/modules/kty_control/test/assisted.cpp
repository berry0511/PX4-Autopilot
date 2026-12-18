#include "../BenchModes.hpp"
#include "../MotorSession.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

using Modes = kty::BenchModes;
using Mode = Modes::Mode;
using Loop = kty::QuadRateLoop;

// One vertical degree of freedom; driven by the completed allocation, no attitude plant.
static void fly(double hover, bool position, bool descend)
{
	Modes modes;
	Loop::Sample sample{};
	Loop::Trace trace{};
	Modes::Nav nav{};
	nav.xy = nav.z = true;
	sample.cosine = 1.;
	double z{}, speed{}, drive{}, held{}, drift{}, upper{};
	constexpr double dt = 1. / 800.;
	// Keep the original pre-transition window for uninterrupted holds.
	const int hold_tick = descend ? 16000 : 12000;
	int up = -1;
	for (int tick = 0; tick < 20800; ++tick) {
		sample.time_us += 1250;
		const bool lower = descend && tick >= 12200 && tick < 13000;
		const double throttle = tick >= 1600 && tick < 5600 ? .5 : (lower ? -.3 : 0.);
		sample.idle = throttle < .05;
		const double accel = z > 0. || drive > hover ? 980.665 * (drive / hover - 1.) : 0.;
		sample.up_acceleration = accel;
		nav.down = -.01 * z;
		nav.vd = -.01 * speed;
		nav.ad = -.01 * accel;
		const auto mode = position != (tick >= 8600 && tick < 12200) ? Mode::Position : Mode::Altitude;
		const bool translate = mode == Mode::Position && (tick >= 9000 && tick < 9500);
		assert(modes.step(mode, {0., translate ? .4 : 0., 0., throttle}, nav, sample, M_PI_2, trace, true));
		if (tick < 1600) { assert(!trace.flight.airborne && trace.allocation.collective == 0.); }
		if (trace.flight.airborne && up < 0) { up = tick; }
		if (up >= 0) { assert(trace.flight.airborne); }
		if (tick == 9300 && translate) { assert(trace.horizontal.velocity(1) > 39.); }
		if (tick == 12000) { upper = z; }
		if (tick == hold_tick) { held = z; }
		if (tick > hold_tick) { drift = fmax(drift, fabs(z - held)); }
		z += speed * dt + .5 * dt * dt * accel;
		speed += dt * accel;
		drive += dt / .07 * (trace.allocation.collective - drive);
	}
	printf("hover %.0f position %d detected %d upper %.4f descend %d z %.4f drift %.4f cm v %.4f cm/s\n", hover, position, up, upper, descend, z, drift, speed);
	if (descend) { assert(z < upper - 10.); }
	else { assert(fabs(z - upper) < 3.); }
	assert(up >= 1600 && up < 5600 && z > 50. && drift < 3. && fabs(speed) < 1.);
}

int main()
{
	for (double hover : {25., 40., 55.}) {
		for (bool descend : {false, true}) {
			fly(hover, false, descend);
			fly(hover, true, descend);
		}
	}
}
