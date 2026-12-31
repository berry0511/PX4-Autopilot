#include "../PilotModes.hpp"
#include "PlantFeedback.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

using Modes = kty::PilotModes;
using Mode = Modes::Mode;
using Loop = kty::QuadRateLoop;
using Time = kty::Timing;

// Match original 800 Hz stimulus times; phase offsets are in local samples.
constexpr int at(int ticks) { return ticks * int(Time::observer_hz) / 800; }

// One vertical degree of freedom; driven by the completed allocation, no attitude plant.
static void fly(double hover, bool position, bool descend, int phase)
{
	Modes modes;
	modes.setManualSpeed(1.f, 1.f); // fixed reference fixture
	modes.setPilotRates(1.f, 1.f, 90.f);
	PlantFeedback plant;
	Loop::Sample sample{};
	Loop::Trace trace{};
	Modes::Nav nav{};
	nav.xy = nav.z = true;
	sample.cosine = 1.;
	kty::HeightControl reference;
	kty::HeightControl::Output expected{};
	double previous{};
	float down = NAN;
	int release = -1;
	bool in_flight{};
	double z{}, speed{}, drive{}, held{}, drift{}, upper{};
	constexpr double dt = 1. / Time::observer_hz;
	// Keep the original pre-transition window for uninterrupted holds.
	const int hold_tick = descend ? at(16000) : at(12000);
	int up = -1;
	for (int tick = 0; tick < at(20800); ++tick) {
		sample.time_us += Time::period_us;
		const bool lower = descend && tick >= at(12200) && tick < at(13000) + phase;
		const double throttle = tick >= at(1600) && tick < at(5600) + phase ? .5 : (lower ? -.3 : 0.);
		sample.idle = Modes::idleStick(false, throttle);
		const double accel = z > 0. || drive > hover ? 980.665 * (drive / hover - 1.) : 0.;
		sample.up_acceleration = accel;
		nav.down = -.01 * z;
		nav.vd = -.01 * speed;
		// Deliberately disagree with the paired IMU, including a reset gap.
		nav.ad = tick % 5 ? -.01 * accel + 2. : NAN;
		const auto mode = position != (tick >= at(8600) && tick < at(12200)) ? Mode::Position : Mode::Altitude;
		const bool translate = mode == Mode::Position && (tick >= at(9000) && tick < at(9500));
		assert(modes.step(mode, {0., translate ? .4 : 0., 0., throttle}, nav, sample, M_PI_2, trace));
		if (trace.allocation_time == sample.time_us) {
			down = throttle > .1 ? -.4f : lower ? .2f : 0.f;
		}

		if (!trace.allocation_time) {
			assert(std::isnan(modes.allocationDown()));
		} else {
			assert(fabsf(modes.allocationDown() - down) < 1.e-6f);
		}

		// Independent schedule: issue ZLock at the first consumption
		// after release, then at 50 Hz (MAX M32).
		if ((tick + 1) % Time::control_divisor == 0) {
			using Command = kty::HeightControl::Command;
			kty::HeightControl::Input h{};
			h.position = -100. * nav.down;
			h.velocity = -100. * nav.vd;
			h.acceleration = accel;
			if (fabs(throttle) > .1) {
				h.command = Command::Velocity;
				h.goal = 100. * Modes::stick(throttle);
				release = -1;
			} else if (in_flight) {
				if (release < 0) { release = tick; }
				h.command = (tick - release) % (Time::observer_hz / 50) == 0 ? Command::Lock : Command::Continue;
			}
			assert(reference.advance(h, trace.vertical, 1., in_flight, previous, .07f, expected));
			assert(trace.height.mode == expected.mode);
			assert(fabs(trace.height.error - expected.error) < 1.e-8);
			assert(fabs(trace.height.trajectory.value - expected.trajectory.value) < 1.e-8);
			assert(fabs(trace.height.throttle - expected.throttle) < 1.e-8);
			in_flight = trace.flight.airborne;
			previous = plant.apply(sample, trace).collective;
		}
		if (tick < at(1600)) { assert(!trace.flight.airborne && trace.allocation.collective == 0.); }
		if (trace.flight.airborne && up < 0) { up = tick; }
		if (up >= 0) { assert(trace.flight.airborne); }
		if (tick == at(9300) && translate) { assert(fabs(trace.horizontal.velocity(1) - 30.) < 1.); }
		if (tick == at(12000)) { upper = z; }
		if (tick == hold_tick) { held = z; }
		if (tick > hold_tick) { drift = fmax(drift, fabs(z - held)); }
		z += speed * dt + .5 * dt * dt * accel;
		speed += dt * accel;
		drive += dt / .07 * (previous - drive);
	}
	printf("hover %.0f position %d detected %d upper %.4f descend %d z %.4f drift %.4f cm v %.4f cm/s\n", hover, position, up, upper, descend, z, drift, speed);
	if (descend) { assert(z < upper - 10.); }
	else { assert(fabs(z - upper) < 3.); }
	assert(up >= at(1600) && up < at(5600) && z > 50. && drift < 3. && fabs(speed) < 1.);
}

// Same ideal ENU plant as position_loop, with the board pilot path and
// allocation feedback. No sensors/transport in this control-only test.
static void translate(double hover, double heading, int phase)
{
	using V = matrix::Vector3d;
	using Q = matrix::Quatd;
	using H = kty::HorizontalControl::Command;
	constexpr double dt = 1. / Time::observer_hz;
	Modes modes;
	modes.setManualSpeed(1.f, 1.f); // fixed reference fixture
	PlantFeedback plant;
	Loop::Sample s{};
	Loop::Trace out{};
	Modes::Nav nav{};
	nav.z = true;
	V pos{}, vel{}, power{}, held{};
	double drive{}, altitude{}, drift{};
	Q q{matrix::Euler<double>{0., 0., heading}};
	bool lift{}, detected{};
	unsigned captures{};
	const int enable = at(9600) + (phase > 0 ? phase : 0);
	// Keep the original zero-impulse regression at its original stick times.
	const int forward_start = phase < 0 ? at(10400) : at(13600);
	V entry{}, entry_speed{}, origin{};
	unsigned brake_ticks{};
	for (int i = 0; i < at(36000); ++i) {
		s.time_us += Time::period_us;
		lift |= drive > hover;
		const double yaw = 2. * atan2(q(3), q(0));
		s.tilt = Q{matrix::Euler<double>{0., 0., -yaw}} * q;
		const V up = q.rotateVector(V{0., 0., 1.});
		// Same expression as KtyControl; rotating a unit vector can round above one.
		s.cosine = 1. - 2. * (q(1) * q(1) + q(2) * q(2));
		const V acc = lift ? up * (980.665 * drive / hover) - V{0., 0., 980.665} : V{};
		s.up_acceleration = acc(2);
		if (i == enable) {
			// Enter Position while moving, on either an observer or a control tick.
			entry = pos;
			if (phase >= 0) {
				vel(0) += 80.;
				vel(1) -= 60.;
			}
			entry_speed = vel;
		}
		if (i == enable + 1 && phase == 0) {
			// Distinguish enable-time velocity from the next 400 Hz sample.
			vel(0) -= 5.;
		}
		nav.xy = i >= enable;
		nav.north = pos(1) * .01;
		nav.east = pos(0) * .01;
		nav.vn = vel(1) * .01;
		nav.ve = vel(0) * .01;
		nav.down = pos(2) * -.01;
		nav.vd = vel(2) * -.01;
		nav.ad = acc(2) * -.01;

		// Short horizontal impulses after brake and capture.
		if (i == (phase < 0 ? at(16000) : at(18200)) || i == at(28000)) {
			vel(0) += 12.;
			vel(1) -= 8.;
		}
		const bool forward = i >= forward_start && i < forward_start + at(3200);
		const bool right = i >= at(22400) && i < at(25600);
		const double throttle = i >= at(1600) && i < at(5600) ? .5 : .08;
		s.idle = Modes::idleStick(false, throttle);
		const auto prior = out.horizontal.mode;
		const Modes::Pilot pilot{right ? .4 : .08, forward ? .4 : -.08, .08, throttle};
		assert(modes.step(nav.xy ? Mode::Position : Mode::Altitude, pilot, nav, s, yaw, out));
		const auto applied = plant.apply(s, out);
		if (i < at(1600)) { assert(out.allocation.collective == 0.); }
		if (out.flight.airborne) { detected = true; }
		assert(!out.flight.crash && (!detected || out.flight.airborne));
		if (i == at(9500)) {
			assert(detected);
			altitude = pos(2);
		}
		if (i >= at(9600)) { drift = fmax(drift, fabs(pos(2) - altitude)); }
		if (i == (Time::control_divisor == 1 ? enable : at(9600) + 1)) {
			assert(out.horizontal.mode == H::Lock);
			assert(fabs(out.horizontal.velocity(0) - entry_speed(0)) < 1.e-8);
			assert(fabs(out.horizontal.velocity(1) - entry_speed(1)) < 1.e-8);
		}
		if (i >= enable && !captures && out.allocation_time == s.time_us) { ++brake_ticks; }
		if (prior == H::Lock && out.horizontal.mode == H::Position) {
			assert(out.allocation_time == s.time_us);
			held = pos + vel * .5;
			++captures;
		}
		if (i == forward_start - 1) {
			assert(captures == 1 && (pos - held).norm() < 1. && vel.norm() < 1.);
			if (phase < 0) {
				assert(brake_ticks == Time::control_hz);
			} else {
				// 100 cm/s, 2000 cm/s³ ramp, then one second settled.
				unsigned braking = 0;
				double remaining = 100., decel = 0.;
				while (remaining > decel * Time::control_dt) {
					remaining -= decel * Time::control_dt;
					decel = fmax(10., fmin(600., decel + 2000. * Time::control_dt));
					++braking;
				}
				assert(brake_ticks == Time::control_hz + braking);
				assert((held - entry).dot(entry_speed) > 1000.);
				origin = held;
			}
			printf("entry phase %d hover %.0f heading %.3f brake ticks %u travel %.4f cm residual %.4f cm\n",
			       phase, hover, heading, brake_ticks, (held - entry).norm(), (pos - held).norm());
		}
		if (i == at(22000) || i == at(36000) - 1) {
			const V delta = pos - origin;
			const double x = delta(0) * cos(heading) + delta(1) * sin(heading);
			const double y = delta(0) * sin(heading) - delta(1) * cos(heading);
			printf("hover %.0f yaw %.3f captures %u forward %.3f right %.3f driftZ %.3f speed %.4f\n",
			       hover, heading, captures, x, y, drift, vel.norm());
			assert(captures == (i == at(22000) ? 2u : 3u));
			assert(fabs(x - 120.) < 25. && fabs(y - (i == at(22000) ? 0. : 120.)) < 25.);
			assert((pos - held).norm() < 1. && vel.norm() < 1. && drift < 3.);
		}
		pos += vel * dt + acc * (.5 * dt * dt);
		vel += acc * dt;
		q = q * Q{matrix::AxisAngle<double>{s.gyro * dt}};
		q.normalize();
		s.gyro += power * dt;
		for (int k = 0; k < 3; ++k) {
			const double u = applied.realized(k);
			power(k) += k == 2 ? u - power(k) : dt / .07 * (5.5 * u - power(k));
		}
		drive += dt / .07 * (applied.collective - drive);
	}
}

int main()
{
	const double edge = Modes::neutral;
	for (double sign : {-1., 1.}) {
		assert(Modes::stick(sign * edge) == 0.);
		assert(Modes::stick(sign * .08) == 0.);
		const double above = sign * double(std::nextafter(.1f, 1.f));
		assert(Modes::stick(above) * sign > 0.);
		assert(Modes::idleStick(false, above) == (sign < 0.));
	}

	for (double hover : {25., 40., 55.}) {
		for (int phase : {-1, 0, 1}) {
			translate(hover, 0., phase);
			translate(hover, M_PI_2, phase);
		}
		for (bool descend : {false, true}) {
			for (int phase : {0, 1}) {
				fly(hover, false, descend, phase);
				fly(hover, true, descend, phase);
			}
		}
	}
}
