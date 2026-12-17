#include "../QuadRateLoop.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

// Ideal ENU plant driven only by post-allocation collective and moments.
int main()
{
	using V = matrix::Vector3d;
	using Q = matrix::Quatd;
	constexpr double dt = 1. / 800.;
	constexpr double lag = .07f;

	for (double hover : {25., 40., 55.}) {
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

		for (int i = 0; i < 32000; ++i) {
			s.time_us += 1250;

			if (i == 2) {
				z.command = kty::HeightControl::Command::Continue;
			}

			if (!lift && drive > hover) {
				lift = i;
			}
			t.yaw = 2. * atan2(q(3), q(0));
			s.tilt = Q{matrix::Euler<double>{0., 0., -t.yaw}} * q;
			const V up = q.rotateVector(V{0., 0., 1.});
			s.cosine = up(2);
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

			assert(loop.stepAngles(s, t, out, &z, &xy));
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
				const double u = out.allocation.realized(k);
				power(k) += k == 2 ? u - power(k) : dt / lag * (5.5 * u - power(k));
			}

			drive += dt / lag * (out.allocation.collective - drive);
		}

		printf("end %.3f %.3f %.3f speed %.5f peak %.4f allocations %u\n",
		       pos(0), pos(1), pos(2), vel.norm(), peak, allocations);
		assert((pos - V{-100., 150., 150.}).norm() < 1. && vel.norm() < 1.);
		assert(detected > lift && detected - lift < 800);
		printf("lift %u detected %u delay %.4f s\n", lift, detected, (detected - lift) * dt);
		assert(allocations == 16000 && peak > .1);
		assert(fabs(t.yaw + .6) < .01);
		s.time_us += 1250;
		xy.velocity(0) = NAN;
		assert(!loop.stepAngles(s, t, out, &z, &xy) && !out.allocation_time);
		assert(!loop.stepAngles(s, t, out, &z));
	}
}
