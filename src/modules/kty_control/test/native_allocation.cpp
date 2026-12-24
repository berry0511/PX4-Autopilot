// Host regression. Compile with KtyControl.cpp's SITL definitions and
// libControlAllocation, not the historical QuadAllocation test path.
#include "../ImuGrid.hpp"
#include "../NativeAllocation.hpp"
#include <uORB/topics/vehicle_imu.h>
#include <cassert>
#include <cstdio>
#include <initializer_list>

#ifndef KTY_PX4_ALLOCATION
#error This test requires the PX4 allocation path
#endif

using Loop = kty::QuadRateLoop;
using Time = kty::Timing;

static void batch()
{
	Loop::Command reference[32]{};

	for (int batch_size : {1, 2}) {
		kty::ImuGrid grid;
		kty::PilotModes modes;
		Loop::Trace trace{};
		unsigned count{};
		uint64_t sent{};

		for (unsigned i = 0; i < 33 * Time::control_divisor; ++i) {
			vehicle_imu_s imu{};
			imu.timestamp_sample = 1000000 + i * Time::period_us;
			imu.delta_angle_dt = imu.delta_velocity_dt = Time::period_us;
			imu.delta_angle[0] = .0001f;
			kty::ImuGrid::Pose pose{};
			pose.q = matrix::Quatd{matrix::Euler<double>{.15, -.1, 0.}};
			// Single-rate publishes each sample; dual-rate coalesces observer pairs.
			const bool wait = Time::control_divisor == 2 && batch_size == 2 && i >= 2 && !(i % 2);
			const uint64_t now = imu.timestamp_sample + 150 + (wait ? Time::period_us : (batch_size == 2 ? 100 : 0));
			const unsigned rc = grid.push(imu, imu.timestamp_sample, pose, now, [&](const kty::ImuGrid::Bin &bin) {
				Loop::Sample sample{};
				sample.time_us = bin.end;
				sample.tilt = bin.pose.q;
				sample.cosine = sample.tilt.dcm_z()(2);
				sample.gyro = bin.angle * double(Time::observer_hz);
				const double stick = .12 * sin(.05 * double(i));
				return modes.step(kty::PilotModes::Mode::Stabilized, {.2, -.1, .4, stick}, {}, sample, 0., trace);
			});
			assert(rc == 0);

			// Model KtyControl's batch-end publish eligibility, not actual arming.
			if (wait || trace.allocation_time <= sent || trace.allocation_time > now
			    || now - trace.allocation_time > kty::ImuGrid::max_age) { continue; }

			assert(count < 32 && trace.throttle > 0.);
			sent = trace.allocation_time;

			if (batch_size == 1) {
				reference[count] = trace;

			} else {
				const auto &expected = reference[count];
				assert(expected.allocation_time == sent && fabs(trace.throttle - expected.throttle) < 1.e-10);

				for (int axis = 0; axis < 3; ++axis) {
					assert(fabs(expected.request(axis) - trace.request(axis)) < 1.e-10);
				}
			}

			++count;
		}

		assert(count == 32);
	}

	for (int axis = 0; axis < 3; ++axis) {
		double peak = 0.;

		for (auto &cmd : reference) { peak = fmax(peak, fabs(cmd.request(axis))); }

		assert(peak > 1.e-6);
	}

	puts("PASS 32 paired command IDs: variable thrust and three torque components");
}

static void lifecycle()
{
	Loop loop;
	Loop::Trace trace{};
	Loop::Target target{};
	target.throttle = 50.;
	target.gain_scale = 1.;
	Loop::Sample sample{};
	sample.cosine = 1.;
	assert(loop.reset());

	for (int i = 1; i <= 6; ++i) {
		sample.time_us = Time::period_us * i;
		sample.observer_only = i == 4;
		sample.stopped = i == 5;
		target.throttle = i * 10.;
		assert(loop.step(sample, target, trace));
		const int tick = Time::control_divisor == 1 ? (i == 5 ? 0 : (i == 4 ? 3 : i)) :
				 (i == 1 || i == 5 ? 0 : (i == 6 ? 6 : 2));
		assert(trace.allocation_time == uint64_t(tick * Time::period_us));
		assert(fabs(trace.throttle - tick * 10.) < 1.e-10);
	}

	assert(loop.reset());
	sample.time_us += Time::period_us;
	assert(loop.step(sample, target, trace));
	if (Time::control_divisor == 1) {
		assert(trace.allocation_time == sample.time_us && fabs(trace.throttle - target.throttle) < 1.e-10);
	} else {
		assert(!trace.allocation_time && fabs(trace.throttle) < 1.e-10);
	}
	puts("PASS catch-up, stop, restart and reset");
}

static void delayed()
{
	kty::NativeAllocation::FeedbackWindow window;
	assert(!window.accept(0, 1));

	for (uint64_t i = 1; i <= 100; ++i) {
		const uint64_t stamp = i * 2500;
		window.sent.push({stamp});
		assert(!window.accept(stamp, stamp));
		assert(!window.accept(stamp - 1, stamp + 1250));

		if (i > 1) {
			assert(window.accept(stamp - 2500, stamp + 1250));
			assert(!window.accept(stamp - 2500, stamp + 1250));
			assert(!window.accept(stamp - 5000, stamp + 1250));
		}
	}

	assert(window.accept(250000, 251250));
	window.reset();
	window.sent.push({300000});
	assert(!window.accept(250000, 301250));

	for (uint64_t i = 1; i <= 4; ++i) { window.sent.push({300000 + 2500 * i}); }

	assert(!window.accept(300000, 311250));
	assert(window.accept(302500, 311250));
	assert(window.accept(310000, 311250));
	assert(!window.accept(307500, 311250));
	puts("PASS 99 consecutive late replies; duplicate, skipped, future, old session and reordered IDs rejected");
}

struct Projection : ControlAllocationPseudoInverse {
	using ControlAllocationPseudoInverse::updatePseudoInverse;
};

static void geometry(bool x500)
{
	Projection projection, allocator;
	matrix::Matrix<float, 6, 16> e{};

	for (int i = 0; i < 4; ++i) {
		const bool front = i == 0 || i == 2;
		const bool right = i == 0 || i == 3;
		e(0, i) = (right ? -1 : 1) * (x500 ? (front ? .22f : .20f) : 1.f) * 6.5f;
		e(1, i) = (front ? 1 : -1) * (x500 ? .13f : 1.f) * 6.5f;
		e(2, i) = (i < 2 ? 1 : -1) * .05f * 6.5f;
		e(5, i) = -6.5f;
	}

	for (auto *m : {&projection, &allocator}) {
		ControlAllocation::ActuatorVector high{};
		high.setAll(1.f);
		m->setActuatorMax(high);
		m->setActuatorMin({});
		m->setNormalizeRPY(true);
		m->setEffectivenessMatrix(e, {}, {}, 4, true);
		m->updatePseudoInverse();
	}

	unsigned clipped{};

	for (int axis = 0; axis < 3; ++axis) {
		for (float demand : {-.95f, -.08f, .08f, .95f}) {
			matrix::Vector<float, 6> sp{};
			sp(5) = -.5f;
			sp(axis) = demand;
			allocator.setControlSetpoint(sp);
			allocator.allocate();
			const auto raw = allocator.getActuatorSetpoint();
			bool outside = false;

			for (int i = 0; i < 4; ++i) {
				assert(std::isfinite(raw(i)));
				outside |= raw(i) < 0.f || raw(i) > 1.f;
			}

			allocator.setActuatorSetpoint(raw); // Apply the PX4 motor limits.
			projection.setActuatorSetpoint(allocator.getActuatorSetpoint());
			const auto actual = projection.getAllocatedControl();
			const matrix::Vector<float, 6> error = actual - sp;
			const matrix::Vector<float, 6> diff = actual - allocator.getAllocatedControl();
			assert(diff.norm() < 1.e-6f && actual(axis) * demand > 0.f);
			assert(outside ? error.norm() > .01f : error.norm() < .0001f);
			clipped += outside;
		}
	}

	assert(clipped == (x500 ? 4u : 6u));
	printf("PASS %s: 12 axis cases, %u clipped (pseudo-inverse projection)\n", x500 ? "X500" : "H743", clipped);
}

int main()
{
	batch();
	lifecycle();
	delayed();
	geometry(false);
	geometry(true);
}
