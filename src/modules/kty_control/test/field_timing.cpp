#include "../ImuGrid.hpp"
#include <uORB/topics/vehicle_imu.h>
#include <cassert>
#include <cstdio>
#include <algorithm>
#include <initializer_list>

using Grid = kty::ImuGrid;
using Modes = kty::PilotModes;
using Loop = kty::QuadRateLoop;
using Time = kty::Timing;
constexpr bool synchronous = Time::control_divisor == 1;
static_assert(synchronous ? Time::observer_hz == 250 : Time::observer_hz == 800, "supported clocks");
#ifndef KTY_PX4_ALLOCATION
#error Use native allocation for the controller test
#endif

// Synthetic asynchronous clocks around the observed board cadence, not
// an interpolation of downsampled ULog. Feedback mirrors the last publication.
static void climb(Modes::Mode mode, unsigned delay, unsigned cost)
{
	Grid grid;
	Grid::Pose pose{};
	pose.nav.z = pose.nav.xy = true;
	Modes modes;
	Loop::Trace out{};
	uint64_t last = 0, sent = 0;
	double applied = 0.;
	unsigned published = 0, skipped = 0;
	constexpr uint64_t origin = 100000000000ULL;
	uint64_t prev = origin;

	for (unsigned i = 1; i <= (synchronous ? 751 : 2002); ++i) {
		const uint64_t g = origin + i * (synchronous ? Grid::period : 1499ULL);
		const uint64_t a = synchronous ? g : origin + (g - origin + 621) / 1243 * 1243;
		const uint64_t now = std::max(a, g) + delay;
		vehicle_imu_s imu{};
		imu.timestamp_sample = g;
		imu.delta_angle_dt = synchronous ? Grid::period : 1499;
		imu.delta_velocity_dt = a - prev;
		prev = a;
		const unsigned result = grid.push(imu, a, pose, now, [&](const Grid::Bin &bin) {
			assert(!last || bin.end == last + Grid::period);
			last = bin.end;
			Loop::Sample s{};
			s.time_us = bin.end;
			s.cosine = 1.;
			s.applied.collective = applied;
			s.applied.sample = sent;
			s.applied.missing = sent && s.time_us - sent > 2 * Grid::period;
			s.late_bin = bin.superseded || bin.history_only || Grid::observerOnly(bin.end, now);
			s.observer_only = s.late_bin;
			const auto saved = out.allocation_time;
			const bool ok = modes.step(mode, {0., 0., 0., 1.}, bin.pose.nav, s, 0., out);
			if (s.observer_only) {
				++skipped;
				assert(out.allocation_time == saved);
			}
			return ok;
		});
		assert(!result);
		assert(!grid.checkProgress(now + cost, sent));
		if (out.allocation_time <= sent) { continue; }
		assert(!sent || out.allocation_time - sent >= Time::control_divisor * Grid::period);
		assert(now + cost - out.allocation_time <= Grid::max_age);
		assert(out.throttle >= applied && out.throttle - applied <= 20. / Time::control_hz + 1.e-6);
		applied = out.throttle;
		sent = out.allocation_time;
		++published;
	}
	assert(applied > 30. && applied <= 60.1 && (synchronous ? skipped == 0 : delay < 650 || skipped > 0));
	printf("PASS mode=%u delay=%u cost=%u us three seconds: sent=%u history=%u ramp=%.3f%%\n",
	       unsigned(mode), delay, cost, published, skipped, applied);
}

// A late slot must not consume the first Z-lock request on stick release.
static void center(Modes::Mode mode, double climb)
{
	Modes modes;
	Modes::Nav nav{};
	nav.z = nav.xy = true;
	Loop::Trace trace{};
	Loop::Sample s{};
	s.cosine = 1.;
	s.time_us = 1000000;
	auto step = [&](double stick, unsigned age) {
		s.time_us += Grid::period;
		s.applied.sample = s.time_us - Grid::period;
		s.late_bin = Grid::observerOnly(s.time_us, s.time_us + age);
			s.observer_only = s.late_bin;
		assert(modes.step(mode, {0., 0., 0., stick}, nav, s, 0., trace));
	};

	for (unsigned i = 0; i < 400; ++i) {
		nav.ad = i >= 20 ? -1. : 0.;
		s.up_acceleration = -100. * nav.ad;
		s.applied.collective = i >= 20 ? 40. : 0.;
		step(1., 100);
	}
	assert(trace.flight.airborne);
	for (unsigned i = 0; i < 6; ++i) { step(climb, 100); }
	assert(trace.height.mode == kty::HeightControl::Command::Velocity);
	const auto sent = trace.allocation_time;
	if (!synchronous) { step(climb, 100); }
	step(0., Grid::max_age - Grid::commit_budget + 1);
	step(0., Grid::max_age);
	assert(trace.allocation_time == sent);
	step(0., 100);
	assert(trace.allocation_time == s.time_us);
	assert(trace.height.mode == kty::HeightControl::Command::Lock);
	printf("PASS airborne center mode=%u stick=%.1f: first fresh slot locked Z\n", unsigned(mode), climb);
}

int main()
{
	for (auto mode : {Modes::Mode::Altitude, Modes::Mode::Position}) {
		center(mode, 1.);
		center(mode, -1.);
		for (unsigned delay : {300u, 800u, 950u}) {
			for (unsigned cost : {50u, 100u, 200u, 228u, 250u}) { climb(mode, delay, cost); }
		}
	}

	Grid grid;
	constexpr uint64_t sent = 1500000;
	constexpr unsigned limit = 3 * Time::control_divisor * Time::period_us + Grid::max_age;
	assert(!grid.checkProgress(sent + limit - 1, sent));
	assert(grid.checkProgress(sent + limit, sent) == 8 && grid.fault() == Grid::Fault::Deadline);
	assert(!Grid::observerOnly(sent, sent + Grid::max_age - Grid::commit_budget));
	assert(Grid::observerOnly(sent, sent + Grid::max_age - Grid::commit_budget + 1));
	puts("PASS persistent misses revoke via deadline, no replay");
}
