#include "../BenchGrid.hpp"
#include <cassert>
#include <cstdio>
#include <algorithm>

using Grid = kty::BenchGrid;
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

int main()
{
	check(1250, 1250, 0, false);
	check(1499, 1243, 0, false);
	check(1499, 1243, 590, true);
	check(1268, 1268, 0, false);
	check(1000, 1000, 0, false);
	Grid grid;
	Grid::Pose pose{};
	Imu i{10000, 1250, 1250};
	unsigned count = 0;
	auto emit = [&](const Grid::Bin &) { ++count; return true; };
	assert(grid.push(i, 10000, pose, 10000, emit) == 0);
	assert(grid.push(i, 10000, pose, 10000, emit) == 8);
	assert(grid.push(i, 10000, pose, 10000, emit) == 0);
	i.timestamp_sample = 11250;
	assert(grid.push(i, 11251, pose, 11251, emit) == 8);
	assert(grid.push(i, 11250, pose, 11250, emit) == 0);
	i.timestamp_sample = 12501;
	assert(grid.push(i, 12500, pose, 12501, emit) == 8);
	assert(grid.push(i, 12501, pose, 15002, emit) == 8);
	assert(grid.push(i, 12502, pose, 12501, emit) == 8);
	i.delta_angle_clipping = true;
	assert(grid.push(i, 12501, pose, 12501, emit) == 8);
	i.delta_angle_clipping = false;
	i.delta_velocity[0] = NAN;
	assert(grid.push(i, 12501, pose, 12501, emit) == 8);
	i.delta_velocity[0] = 0;
	assert(grid.push(i, 12501, pose, 12501, emit) == 0);
	i.timestamp_sample += 1250;
	assert(grid.push(i, 13751, pose, 13751, [](const Grid::Bin &) { return false; }) == 7);
	assert(!count);
	puts("PASS duplicate, discontinuities, stale, future, clipping, NaN, consumer rejection");
}
