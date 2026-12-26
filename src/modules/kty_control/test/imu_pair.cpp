// Host-only: raw uORB order, native PX4 integrators and the flight deadline.
// No time substitution in production. Optional file: gyro_end, gyro_dt, accel_dt.
#include <lib/kty/ImuPair.hpp>
#include "../../sensors/Integrator.hpp"
#include "../ImuGrid.hpp"
#include <uORB/topics/vehicle_imu.h>
#include <cassert>
#include <cstdio>
#include <deque>
#include <fstream>

using Pair = kty::ImuPair;
using R = Pair::Result;

template<typename T>
struct Queue {
	std::deque<T> items;
	void push(uint64_t t)
	{
		T raw{};
		raw.timestamp_sample = t;
		raw.x = 1.f;
		items.push_back(raw);
	}
	bool update(T *v)
	{
		if (items.empty()) { return false; }
		*v = items.front();
		items.pop_front();
		return true;
	}
};

struct Fixture {
	Queue<sensor_accel_s> a;
	Queue<sensor_gyro_s> g;
	Pair pair;
	sensors::Integrator accel;
	sensors::IntegratorConing gyro;
	uint64_t last{};
	unsigned count{};

	R tick()
	{
		const R state = pair.next(a, g);
		if (state == R::Dropped || state == R::Wait) { return state; }
		const uint64_t t = pair.accel.timestamp_sample;
		assert(t == pair.gyro.timestamp_sample && t > last);
		const float dt = state == R::Anchor ? 0.f : float(t - last) * 1.e-6f;
		accel.put({pair.accel.x, 0, 0}, dt);
		gyro.put({pair.gyro.x, 0, 0}, dt);
		if (state == R::Ready) {
			matrix::Vector3f dv{}, da{};
			uint32_t ad{}, gd{};
			assert(accel.reset(dv, ad) && gyro.reset(da, gd));
			assert(ad == gd && gd == t - last);
			assert(fabsf(dv(0) - dt) < 1.e-7f && fabsf(da(0) - dt) < 1.e-7f);
			++count;
		} else {
			assert(!accel.integral_ready() && !gyro.integral_ready());
		}
		last = t;
		return state;
	}
};

int main(int argc, char **argv)
{
	Fixture f;
	f.a.push(1000);
	assert(f.tick() == R::Wait);
	f.g.push(1000);
	assert(f.tick() == R::Anchor);
	f.g.push(5000);
	assert(f.tick() == R::Wait);
	f.a.push(5000);
	assert(f.tick() == R::Ready);
	f.g.push(9000);
	f.g.push(13000);
	f.a.push(13000);
	assert(f.tick() == R::Dropped && f.tick() == R::Anchor);
	f.a.push(17000);
	f.g.push(21000);
	assert(f.tick() == R::Dropped && f.tick() == R::Wait);
	f.a.push(21000);
	assert(f.tick() == R::Anchor);
	for (auto t : {21000, 17000, 0}) {
		f.a.push(t);
		f.g.push(t);
		assert(f.tick() == R::Dropped);
	}
	for (uint64_t i = 0; i < 8; ++i) {
		f.g.push(25000 + i * 4000);
		f.a.push(25000 + i * 4000);
	}
	assert(f.tick() == R::Anchor);
	for (int i = 0; i < 7; ++i) { assert(f.tick() == R::Ready); }
	assert(f.tick() == R::Wait && f.count == 8);
	puts("PASS partial arrivals, both loss directions, zero/duplicate/backwards, 8 queued pairs and re-anchoring");

	vehicle_imu_s imu{};
	imu.timestamp_sample = 50000;
	imu.delta_angle_dt = imu.delta_velocity_dt = 4000;
	constexpr unsigned limit = kty::Timing::pair_age_us;
	for (unsigned age : {limit, limit + 1u}) {
		kty::ImuGrid grid;
		assert(grid.push(imu, 50000, {}, 50000 + age, [](auto &) {return true;}) == (age == limit ? 0u : 8u));
	}
	printf("PASS unchanged %u/%u us input age boundary\n", limit, limit + 1);

	if (argc == 2) {
		std::ifstream in(argv[1]);
		uint64_t t{}, gd{}, ad{};
		Fixture run;
		unsigned rows{};
		while (in >> t >> gd >> ad) {
			if (++rows % 2) { run.g.push(t); } else { run.a.push(t); }
			assert(run.tick() == R::Wait);
			if (rows % 2) { run.a.push(t); } else { run.g.push(t); }
			assert(run.tick() == (rows == 1 ? R::Anchor : R::Ready));
		}
		assert(rows > 1 && run.count == rows - 1);
		printf("PASS %u timestamp rows re-fed as synchronous vectors, %u matched integrals (ordering only)\n", rows, run.count);
	}
}
