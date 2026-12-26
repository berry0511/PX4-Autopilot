#include "../ImuGrid.hpp"
#include <cassert>
#include <cstdio>
#include <algorithm>

using Grid = kty::ImuGrid;
struct Imu {
	uint64_t timestamp_sample{};
	unsigned delta_angle_dt{}, delta_velocity_dt{};
	float delta_angle[3]{}, delta_velocity[3]{};
	bool delta_angle_clipping{}, delta_velocity_clipping{};
};

static void check(unsigned gyro, unsigned accel, unsigned phase, bool jitter)
{
	Grid grid;
	Grid::Pose pose{};
	Imu imu{};
	constexpr uint64_t origin = 1000000;
	uint64_t g = origin, a = origin + phase;
	const uint64_t first = a;
	unsigned count = 0;
	double angle = 0., velocity = 0., expected_angle = 0., expected_velocity = 0.;
	unsigned gd = gyro, ad = accel;

	for (unsigned i = 0; i < 30000; ++i) {
		imu.timestamp_sample = g;
		imu.delta_angle_dt = gd;
		imu.delta_velocity_dt = ad;
		imu.delta_angle[0] = float((i % 9 + 1) * gd);
		imu.delta_velocity[1] = float((i % 13 + 1) * ad);
		pose.q(0) = i % 2 ? -1. : 1.;
		pose.nav.north = double(g);

		if (i) {
			expected_angle += double((i % 9 + 1) * (g - std::max(first, g - gd)));
			expected_velocity += double((i % 13 + 1) * ad);
		}

		const auto code = grid.push(imu, a, pose, std::max(a, g), [&](const Grid::Bin &bin) {
			assert(bin.end == first + (++count) * Grid::period && bin.end <= std::min(g, a));
			assert(fabs(bin.pose.nav.north - double(bin.end)) < 1.e-6);
			assert(fabs(fabs(bin.pose.q(0)) - 1.) < 1.e-9);
			angle += bin.angle(0);
			velocity += bin.velocity(1);
			return true;
		});
		assert(!code);
		const uint64_t end = first + count * Grid::period;
		assert(end <= std::max(first, std::min(g, a)));
		if (i) {
			assert(std::min(g, a) - end < Grid::period);
			if (end >= g - gd) { assert(fabs(angle - (expected_angle - (g - end) * (i % 9 + 1))) < 1.e-5); }
			if (end >= a - ad) { assert(fabs(velocity - (expected_velocity - (a - end) * (i % 13 + 1))) < 1.e-5); }
		}

		gd = gyro + (jitter ? (i % 2 ? 40 : -40) : 0);
		g += gd;
		const uint64_t prev = a;
		while (a + accel <= g + phase) { a += accel; }
		ad = a - prev;
	}
	printf("PASS gyro=%u accel=%u phase=%u jitter=%d inputs=30000 bins=%u\n", gyro, accel, phase, int(jitter), count);
}

// Model a faster independent accelerometer: pair at the nearer endpoint,
// then charge transport and estimator latency, not just conversion time.
static void check_latency(bool nearest, unsigned latency)
{
	Grid grid;
	Grid::Pose pose{};
	Imu imu{};
	constexpr uint64_t origin = 100000000000ULL;
	uint64_t prev = origin;
	unsigned count = 0, late = 0, historical = 0;
	uint64_t first = 0, last = 0;

	for (unsigned i = 1; i <= 53370; ++i) {
		const uint64_t g = origin + i * 1499ULL;
		const uint64_t a = origin + (g - origin + (nearest ? 621 : 0)) / 1243 * 1243;
		imu.timestamp_sample = g;
		imu.delta_angle_dt = 1499;
		imu.delta_velocity_dt = a - prev;
		prev = a;
		const uint64_t now = std::max(a, g) + latency;
		const unsigned before = count;
		const auto code = grid.push(imu, a, pose, now, [&](const Grid::Bin &bin) {
			assert(bin.end <= std::min(g, a));
			assert(bin.superseded == (std::min(g, a) - bin.end >= Grid::period));
			assert(bin.history_only == (now - bin.end > Grid::max_age));
			assert(now - bin.end <= Grid::max_age + Grid::period);
			if (bin.history_only) { ++historical; }
			if (!first) { first = bin.end; }
			if (nearest && latency <= 600 && last) { assert(bin.end == last + Grid::period); }
			last = bin.end;
			++count;
			return true;
		});

		if (code) {
			assert(code == 8 && grid.fault() == Grid::Fault::Deadline);
			++late;

		} else if (count != before) {
			assert(now - last <= Grid::max_age + Grid::period);
		}
	}

	if (nearest && latency <= 600) {
		assert(!late && count > 63990 && last - first == (count - 1) * Grid::period);

	} else {
		assert(!late && historical > 0 && count > 63990 && last - first == (count - 1) * Grid::period);
	}

	printf("PASS nearest=%d delay=%u inputs=53370 bins=%u deadline_rejects=%u observer_only=%u\n", int(nearest), latency, count, late, historical);
}

// First valid XY coincides with an Altitude -> Position request. Never
// extrapolate it backwards or emit a new allocation from older history.
static void entry(unsigned gyro, unsigned accel)
{
	using Modes = kty::PilotModes;
	using Mode = Modes::Mode;
	for (unsigned n = 10; n < 42; ++n) {
		Grid grid;
		Grid::Pose p{};
		p.nav.z = true;
		Modes modes;
		kty::QuadRateLoop::Sample sample{};
		kty::QuadRateLoop::Trace trace{};
		sample.cosine = 1.;
		const uint64_t start = 1000000;
		const uint64_t entry_time = start + gyro * n;
		uint64_t a = start;
		for (unsigned j = 0; j <= n + 5; ++j) {
			const uint64_t g = start + j * gyro;
			const uint64_t old = a;
			a = start + (g - start + accel / 2) / accel * accel;
			Imu imu{g, gyro, j ? unsigned(a - old) : accel};
			p.nav.xy = g >= entry_time;
			p.nav.ve = p.nav.xy ? .75 : NAN;
			const Mode mode = p.nav.xy ? Mode::Position : Mode::Altitude;
			assert(!grid.push(imu, a, p, std::max(a, g) + 300, [&](const Grid::Bin &bin) {
				const auto previous = trace.allocation_time;
				sample.time_us = bin.end;
				assert(bin.pose.nav.xy == (bin.end >= entry_time));
				if (bin.pose.nav.xy) { assert(fabs(bin.pose.nav.ve - .75) < 1.e-12); }
				assert(modes.step(mode, {}, bin.pose.nav, sample, 0., trace, j >= n ? entry_time : 0));
				if (j >= n && bin.end < entry_time) { assert(trace.allocation_time == previous); }
				return true;
			}));
		}
		assert(trace.allocation_time >= entry_time);
		sample.time_us += Grid::period;
		if (n % 2) { p.nav.xy = false; } else { p.nav.ve = NAN; }
		assert(!modes.step(Mode::Position, {}, p.nav, sample, 0., trace, entry_time));
		assert(!trace.allocation_time);
	}
	printf("PASS Altitude -> Position, no early XY or allocation, current loss rejected: %u/%u\n", gyro, accel);
}

// A covered, fresh allocation before the edge must survive if XY was
// already valid. Otherwise the next two late allocations can let the
// existing 10 ms output watchdog expire.
static void fresh_entry()
{
	using Modes = kty::PilotModes;
	using Mode = Modes::Mode;
	Modes modes;
	kty::QuadRateLoop::Sample s{};
	kty::QuadRateLoop::Trace t{};
	s.cosine = 1.;
	s.idle = true;
	Modes::Nav nav{};
	nav.z = nav.xy = true;
	Grid grid;
	constexpr uint64_t start = 100000;
	for (unsigned i = 0; i < 2; ++i) {
		s.time_us = start - 1250 + 1250 * i;
		assert(modes.step(Mode::Altitude, {}, nav, s, 0., t));
	}
	assert(t.allocation_time == start);
	unsigned last_g = 0, last_a = 0;
	unsigned inputs[][3] = {{0, 0, 0}, {472, 41, 1622}, {1971, 2527, 3650}, {3470, 3770, 4500},
		{4969, 5013, 5500}, {6468, 6256, 7600}, {7967, 7499, 8300}, {9466, 9985, 10600}};
	for (auto &r : inputs) {
		const unsigned g = r[0], a = r[1], now = r[2];
		const bool pos = g >= 3470;
		Imu imu{start + g, g ? g - last_g : 1499, a ? a - last_a : 1243};
		last_g = g;
		last_a = a;
		assert(!grid.push(imu, start + a, {{}, nav}, start + now, [&](const Grid::Bin &bin) {
			s.time_us = bin.end;
			s.observer_only = start + now - bin.end > Grid::max_age;
			return modes.step(pos ? Mode::Position : Mode::Altitude, {}, bin.pose.nav, s, 0., t,
					  pos ? start + 3470 : 0);
		}));
		assert(t.allocation_time == start + (pos ? 2500 : 0));
	}
	puts("PASS already-valid XY: preserved 2500 us allocation; no stale replacement");
}

int main()
{
	if (Grid::period == 4000) {
		entry(Grid::period, Grid::period);
		check(Grid::period, Grid::period, 0, false);

	} else {
		fresh_entry();
		entry(1250, 1250);
		entry(1499, 1499);
		entry(1499, 1243);
		check_latency(false, 300);
		check_latency(true, 300);
		check_latency(true, 600);
		check_latency(true, 950);
		check(1250, 1250, 0, false);
		check(1499, 1243, 0, false);
		check(1499, 1243, 590, true);
		check(1268, 1268, 0, false);
		check(1000, 1000, 0, false);
	}
	Grid grid;
	Grid::Pose pose{};
	constexpr unsigned next = 10000 + Grid::period;
	constexpr unsigned gap = next + Grid::period + 1;
	Imu i{10000, Grid::period, Grid::period};
	unsigned count = 0;
	auto emit = [&](const Grid::Bin &) { ++count; return true; };
	assert(grid.push(i, 10000, pose, 10000, emit) == 0);
	assert(grid.push(i, 10000, pose, 10000, emit) == 8);
	assert(grid.push(i, 10000, pose, 10000, emit) == 0);
	i.timestamp_sample = next;
	assert(grid.push(i, next + 1, pose, next + 1, emit) == 8);
	assert(grid.push(i, next, pose, next, emit) == 0);
	i.timestamp_sample = gap;
	assert(grid.push(i, gap - 1, pose, gap, emit) == 8);
	assert(grid.push(i, gap, pose, gap + Grid::max_age + 1, emit) == 8);
	assert(grid.push(i, gap + 1, pose, gap, emit) == 8);
	i.delta_angle_clipping = true;
	assert(grid.push(i, gap, pose, gap, emit) == 8);
	i.delta_angle_clipping = false;
	i.delta_velocity[0] = NAN;
	assert(grid.push(i, gap, pose, gap, emit) == 8);
	i.delta_velocity[0] = 0;
	assert(grid.push(i, gap, pose, gap, emit) == 0);
	i.timestamp_sample += Grid::period;
	assert(grid.push(i, gap + Grid::period, pose, gap + Grid::period, [](const Grid::Bin &) { return false; }) == 7);
	assert(!count);
	puts("PASS duplicate, discontinuities, stale, future, clipping, NaN, consumer rejection");
}
