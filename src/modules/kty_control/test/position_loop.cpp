#include "../QuadRateLoop.hpp"
#include "PlantFeedback.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

// Ideal ENU plant driven only by post-allocation collective and moments.
int main()
{
	using V = matrix::Vector3d;
	using Mode = kty::HorizontalControl::Command;
	using Q = matrix::Quatd;
	constexpr double dt = 1. / double(kty::Timing::observer_hz);
	constexpr double lag = .07f;

	for (double hover : {25., 40., 55.}) {
		PlantFeedback plant;
		kty::QuadRateLoop loop;
		kty::QuadRateLoop::Sample s{};
		kty::QuadRateLoop::AngleTarget t{};
		kty::QuadRateLoop::Trace out{};
		kty::HeightControl::Input z{};
		kty::HorizontalControl::Input xy{};
		assert(loop.reset(true, true, true, true));
		t.gain_scale = 1.;
		z.command = kty::HeightControl::Command::Takeoff;
		z.goal = 300.;
		Q q{};
		V pos{}, vel{}, power{};
		double drive{}, peak{};
		unsigned allocations{}, lift{}, detected{};

		matrix::Vector2<double> held{};
		unsigned locks{}, braking{};

		for (int i = 0; i < 56000; ++i) {
			s.time_us += kty::Timing::period_us;

			if (i == kty::Timing::control_divisor) {
				z.command = kty::HeightControl::Command::Continue;
			}

			if (!lift && drive > hover) {
				lift = i;
			}
			t.yaw = 2. * atan2(q(3), q(0));
			s.tilt = Q{matrix::Euler<double>{0., 0., -t.yaw}} * q;
			const V up = q.rotateVector(V{0., 0., 1.});
			// Same as KtyControl: rotating a unit vector may round above 1.
			s.cosine = 1. - 2. * (q(1) * q(1) + q(2) * q(2));
			const V acc = lift ? up * (980.665 * drive / hover) - V{0., 0., 980.665} : V{};
			s.up_acceleration = z.acceleration = acc(2);
			z.position = pos(2);
			z.velocity = vel(2);
			xy.position = {pos(0), pos(1)};
			xy.velocity = {vel(0), vel(1)};

			if (i == 9600) {
				z.command = kty::HeightControl::Command::Position;
				t.angles(2) = 1.;
				xy.goal = {300., -200.};
			}

			if (i == 20800) {
				printf("hover %.0f first %.3f %.3f %.3f\n", hover, pos(0), pos(1), pos(2));
				assert((pos - V{300., -200., 300.}).norm() < 1.);
				xy.goal = {-100., 150.};
				z.goal = 150.;
				t.angles(2) = -.6;
			}

			if (i == 32000) {
				assert((pos - V{-100., 150., 150.}).norm() < 1. && vel.norm() < 1.);
				assert(allocations == 32000 / kty::Timing::control_divisor);
			}

			if (i >= 32000) {
				xy.command = Mode::Continue;

				if (i == 32001 || i == 44001) {
					xy.command = Mode::Velocity;
					xy.goal = i == 32001 ? matrix::Vector2<double>{250., -100.} : matrix::Vector2<double>{-200., 150.};

				} else if (i == 35201 || i == 47201) {
					xy.command = i == 35201 ? Mode::Lock : Mode::LockFast;
					xy.brake_limit = 200.;
					braking = 0;
				}
			}

			const auto prior = out.horizontal.mode;
			assert(loop.stepAngles(s, t, out, &z, &xy));
			const auto applied = plant.apply(s, out);

			if (out.allocation_time == s.time_us && i >= 32000) {
				if (out.horizontal.mode == Mode::Lock) {
					++braking;

				} else if (prior == Mode::Lock && out.horizontal.mode == Mode::Position) {
					held = xy.position + xy.velocity * .5;
					assert(out.horizontal.velocity.norm() == 0.);
					assert(locks == 0 ? braking + 1 > kty::Timing::control_hz : braking + 1 == kty::Timing::control_hz);
					printf("hover %.0f brake ticks %u hold %.2f %.2f\n", hover, braking + 1, held(0), held(1));
					++locks;
				}
			}

			if (i == 44000 || i == 55999) {
				assert(locks == (i == 44000 ? 1u : 2u));
				assert((xy.position - held).norm() < 1. && vel.norm() < 1.);
			}

			if (out.flight.airborne && !detected) {
				assert(lift && out.allocation_time == s.time_us);
				detected = i;
			}

			assert(!out.flight.crash && (!detected || out.flight.airborne));
			allocations += out.allocation_time == s.time_us;
			peak = fmax(peak, out.horizontal.tilt.norm());
			pos += vel * dt + acc * (.5 * dt * dt);
			vel += acc * dt;
			q = q * Q{matrix::AxisAngle<double>{s.gyro * dt}};
			q.normalize();
			s.gyro += power * dt;

			for (int k = 0; k < 3; ++k) {
				const double u = applied.realized(k);
				power(k) += k == 2 ? u - power(k) : dt / lag * (5.5 * u - power(k));
			}

			drive += dt / lag * (applied.collective - drive);
		}

		printf("end %.3f %.3f %.3f speed %.5f peak %.4f allocations %u\n",
		       pos(0), pos(1), pos(2), vel.norm(), peak, allocations);
		assert(fabs(pos(2) - 150.) < 1.);
		assert(detected > lift && detected - lift < kty::Timing::observer_hz);
		printf("lift %u detected %u delay %.4f s\n", lift, detected, (detected - lift) * dt);
		assert(allocations == 56000 / kty::Timing::control_divisor && peak > .1);
		assert(fabs(t.yaw + .6) < .01);
		s.time_us += kty::Timing::period_us;
		xy.velocity(0) = NAN;
		assert(!loop.stepAngles(s, t, out, &z, &xy) && !out.allocation_time);
		assert(!loop.stepAngles(s, t, out, &z));
	}
}
