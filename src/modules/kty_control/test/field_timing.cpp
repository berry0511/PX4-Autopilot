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
static_assert(Time::observer_hz == 800 && Time::control_hz == 400, "board clock");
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

	for (unsigned i = 1; i <= 2002; ++i) {
		const uint64_t g = origin + i * 1499ULL;
		const uint64_t a = origin + (g - origin + 621) / 1243 * 1243;
		const uint64_t now = std::max(a, g) + delay;
		vehicle_imu_s imu{};
		imu.timestamp_sample = g;
		imu.delta_angle_dt = 1499;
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
			s.late_bin = bin.history_only || Grid::observerOnly(bin.end, now);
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
	assert(applied > 30. && applied <= 60.1 && (delay < 650 || skipped > 0));
	printf("PASS mode=%u delay=%u cost=%u us three seconds: sent=%u history=%u ramp=%.3f%%\n",
	       unsigned(mode), delay, cost, published, skipped, applied);
}

int main()
{
	for (auto mode : {Modes::Mode::Altitude, Modes::Mode::Position}) {
		for (unsigned delay : {300u, 800u, 950u}) {
			for (unsigned cost : {50u, 100u, 200u}) { climb(mode, delay, cost); }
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
