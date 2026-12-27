#include "../PowerSchedule.hpp"
#include <lib/kty/MotorCurve.hpp>
#include "../Oscillation.hpp"
#include <cassert>
#include <cstdio>

int main()
{
	struct Group {
		enum { NUM_CONTROLS = 12 };
		unsigned timestamp{2}, timestamp_sample{1}, reversible_flags{};
		float control[NUM_CONTROLS]{};
	} motors;

	for (int count = 1; count <= Group::NUM_CONTROLS; ++count) {
		assert(kty::validMotorGroup(motors, count));
		motors.control[count - 1] = NAN;
		assert(!kty::validMotorGroup(motors, count));

		if (count > 1) { assert(kty::validMotorGroup(motors, count - 1)); }

		motors.control[count - 1] = 0.f;
	}

	assert(!kty::validMotorGroup(motors, 0) && !kty::validMotorGroup(motors, 13));
	motors.control[1] = -1.f;
	assert(!kty::validMotorGroup(motors, 2));
	motors.reversible_flags = 2;
	assert(kty::validMotorGroup(motors, 2));
	motors.control[1] = -1.01f;
	assert(!kty::validMotorGroup(motors, 2));
	kty::PowerSchedule p{};
	auto tick = [&](uint64_t t, float v, bool armed, unsigned id, float ref, float temp) {
		p.battery(t, t, id, armed, v);
		p.update(t, armed, ref, 287.26f * 288.15f * 1.225f, temp);
	};
	tick(1000000, 18, false, 1, 20, 15);
	assert(fabsf(p.factor - .9f) < .00001f && !p.unsettled);
	tick(1200000, 24, true, 1, 20, 15);
	assert(fabsf(p.volts - 18.12f) < .00001f && fabsf(p.factor - .906f) < .00001f);
	tick(1200000, 21, true, 1, 20, 15);
	assert(fabsf(p.volts - 18.12f) < .00001f);
	tick(1220000, 24, true, 2, 20, NAN);
	assert(!p.valid && p.unsettled && !p.density_valid && fabsf(p.factor - .926f) < .00001f);
	tick(1500000, 24, false, 2, 0, NAN);
	assert(p.valid && p.key == 2 && p.factor == 1.f);
	tick(1600000, 24, false, 2, 8, NAN);
	assert(p.factor == 3.f);
	p.update(2300000, false, 8, NAN, 15);
	assert(!p.valid && p.factor == 1.f && !p.key);
	tick(2500000, 12, false, 1, 60, 15);
	assert(fabsf(p.factor - .35f) < .00001f);
	tick(2700000, 7, false, 2, 20, 15);
	assert(p.unsettled && fabsf(p.factor - 1.f) < .00001f);
	p.update(2720000, false, 0, 287.26f * 288.15f * .98f, 15);
	assert(fabsf(p.factor - .8f) < .00001f);

	p.baroEpoch(2800000, 42, 1);
	tick(2800000, 24, false, 1, 20, 15);
	assert(p.unsettled);
	p.baroEpoch(2860000, 42, 1);
	tick(2860000, 24, false, 1, 20, 15);
	assert(!p.unsettled);
	p.baroEpoch(2880000, 42, 2);
	tick(2880000, 24, false, 1, 20, 15);
	assert(p.unsettled);
	p.baroEpoch(2940000, 43, 2);
	tick(2940000, 24, false, 1, 20, 15);
	assert(p.unsettled);

	for (unsigned scenario = 0; scenario < 6; ++scenario) {
		kty::Oscillation track{};
		bool hit = false;
		for (unsigned j = 0; j < 400; ++j) {
			const float t = j * .0025f;
			const float s = sinf(2.f * 3.14159265f * 8.f * t);
			const float y = .08f * s * expf((scenario == 1 ? 0.f : 4.f) * t);
			const float u = scenario == 2 ? 0.f : scenario == 3 ? 8.f * sinf(2.f * 3.14159265f * 14.f * t) : y * 10.f;
			const uint64_t time = 1000000 + 2500 * j + (scenario == 4 ? 50000 * (j / 80) : 0);
			hit |= track.update(time, scenario == 5 ? t : y, u);
		}

		assert(hit == (scenario == 0));
	}

	puts("PASS voltage identity, filter, expiry, clamps, density, six growth scenarios");
}
