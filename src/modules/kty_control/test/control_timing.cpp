#include "../ImuGrid.hpp"
#include <uORB/topics/vehicle_imu.h>
#include <cassert>
#include <cstdio>
#include <initializer_list>

// Exercise the production resampler and rate loop at both configured rates.
int main()
{
	using T = kty::Timing;
	using G = kty::ImuGrid;
	using Loop = kty::QuadRateLoop;
	G grid;
	G::Pose pose{};
	pose.q = matrix::Quatd{1., 0., 0., 0.};
	Loop loop;
	Loop::Sample sample{};
	Loop::Target demand{};
	Loop::Trace out{};
	sample.cosine = demand.gain_scale = 1.;
	demand.throttle = 50.;
	assert(loop.reset());
	unsigned count{};
	auto push = [&](uint64_t end, unsigned duration, unsigned age) {
		vehicle_imu_s imu{};
		imu.timestamp_sample = end;
		imu.delta_angle_dt = imu.delta_velocity_dt = duration;
		return grid.push(imu, end, pose, end + age, [&](const G::Bin &b) {
			sample.time_us = b.end;
			sample.observer_only = end + age - b.end > G::max_age;
			++count;
			return loop.step(sample, demand, out);
		});
	};
	constexpr unsigned p = T::period_us;
	uint64_t t = 121884716;
	assert(!push(t, p, 0));
	// sess189: a real 8714 us integral, received only 715 us after
	// its endpoint. At the board rate use the equivalent grid phase.
	const unsigned dt = T::observer_hz == 250 ? 8714 : 2 * p + 220;
	t += dt;
	assert(!push(t, dt, T::observer_hz == 250 ? 715 : p / 6));
	assert(count == 2 && out.allocation_time == 121884716 + 2 * p);
	t += p;
	assert(push(t, p, G::max_age + 1) == 8 && count == 2);
	loop.reanchor();
	t += p;
	assert(!push(t, p, 0) && count == 2);
	t += p;
	assert(!push(t, p, 0));
	if (T::control_divisor == 2) {
		assert(!out.allocation_time);
		t += p;
		assert(!push(t, p, 0));
	}
	assert(out.allocation_time == t && out.throttle == 50.);
	loop.discardCommand();
	if (T::control_divisor == 2) {
		t += p;
		assert(!push(t, p, 0) && !out.allocation_time);
	}
	t += 2 * p;
	assert(push(t, p, 0) == 8 && grid.fault() == G::Fault::Continuity);
	assert(!push(t + p, p, G::max_age));
	assert(push(t + 10 * p, 9 * p, 0) == 8);
	// A position/altitude transition after the control tick must
	// invalidate the pending command without reinitializing flight state.
	kty::PilotModes modes;
	kty::PilotModes::Nav nav{};
	nav.xy = nav.z = true;
	nav.down_speed = .5;
	Loop::Sample s{};
	s.cosine = 1.;
	s.time_us = 5000000;
	for (unsigned i = 0; i < T::control_divisor; ++i) {
		s.time_us += p;
		assert(modes.step(kty::PilotModes::Mode::Position, {}, nav, s, 0., out));
	}
	assert(out.allocation_time == s.time_us);
	modes.discardCommand();
	s.time_us += p;
	assert(modes.step(kty::PilotModes::Mode::Altitude, {}, nav, s, 0., out));
	assert(out.allocation_time == (T::control_divisor == 2 ? 0 : s.time_us));
	if (T::control_divisor == 2) {
		s.time_us += p;
		assert(modes.step(kty::PilotModes::Mode::Altitude, {}, nav, s, 0., out));
		assert(out.allocation_time == s.time_us);
	}
	puts("PASS pending command discarded at mode transition");
	// Ground cancellation must also win when the batch ends on a
	// non-control tick. A tilt error exposes an uncorrected torque.
	using Modes = kty::PilotModes;
	for (const auto request : {Modes::Guidance::Hold, Modes::Guidance::Land, Modes::Guidance::Hold}) {
		modes.discardCommand();
		for (unsigned i = 0; i < T::observer_hz; ++i) {
			s.time_us += p;
			assert(modes.step(Modes::Mode::Position, {}, nav, s, 0., out, 0, Modes::Guidance::Takeoff, 250.));
		}
		assert(out.throttle > 0. && !out.flight.airborne);
		modes.discardCommand();
		s.gyro(0) = .15;
		s.tilt = matrix::Quatd{matrix::Euler<double>{.12, 0., 0.}};
		for (unsigned i = 0; i < T::control_divisor; ++i) {
			s.time_us += p;
			assert(modes.step(Modes::Mode::Position, {}, nav, s, 0., out, 0, request));
		}
		const auto cancelled = s.time_us;
		assert(!out.flight.airborne && out.allocation_time == cancelled);
		assert(out.throttle == 0. && out.request.norm() == 0.);
		if (T::control_divisor == 2) {
			s.time_us += p;
			assert(modes.step(Modes::Mode::Position, {}, nav, s, 0., out, 0, request));
			assert(out.allocation_time == cancelled && out.throttle == 0. && out.request.norm() == 0.);
			s.time_us += p;
			assert(modes.step(Modes::Mode::Position, {}, nav, s, 0., out, 0, request));
			assert(out.allocation_time == s.time_us && out.throttle == 0. && out.request.norm() == 0.);
		}
	}
	puts("PASS cancellation persists across observer ticks");
	printf("PASS %u/%u: duration vs delivery age, stale rejection, re-anchor, no replay, continuity and bounded coverage\n",
	       T::observer_hz, T::control_hz);
}
