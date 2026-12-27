#include "../NavigationOutput.hpp"
#include <cassert>
#include <cstdio>

int main()
{
	vehicle_global_position_s global{};
	global.lat_lon_valid = global.alt_valid = true;
	vehicle_local_position_s state{};
	state.xy_valid = state.z_valid = state.v_xy_valid = state.v_z_valid = true;
	state.vx = 1.f;
	state.vy = -2.f;
	state.vz = .5f;
	state.heading = .7f;
	state.heading_good_for_control = true;
	state.vxy_reset_counter = 3;
	using Output = kty::NavigationOutput;
	// ENU centimetres: recover with a delayed moving fix, then keep
	// integrating in the same translated map, not snapping to each fix.
	matrix::Vector3d position{20., -30., 55.};
	matrix::Vector2<double> offset{};
	assert(!Output::translate(position, offset, {NAN, 400.}, {}, .1, true));
	assert(!Output::translate(position, offset, {-300., 400.}, {}, NAN, true));
	assert(offset.norm() == 0. && position(0) == 20.);
	assert(Output::translate(position, offset, {-300., 400.}, {50., -20.}, .1, true));
	assert(position(0) == -295. && position(1) == 398. && position(2) == 55.);
	position = {21., -29., 56.};
	assert(Output::translate(position, offset, {0., 0.}, {}, .1, false));
	assert(position(0) == -294. && position(1) == 399. && position(2) == 56.);

	auto current = state;
	assert(Output::prepareVehiclePosition(current, global));

	// A native stream may still have a previous global update pending.
	for (int fault = 0; fault < 7; ++fault) {
		current = state;

		switch (fault) {
		case 0: current.v_xy_valid = false; break;
		case 1: current.v_z_valid = false; break;
		case 2: current.vx = NAN; break;
		case 3: current.vz = INFINITY; break;
		case 4: current.heading = NAN; break;
		case 5: current.vy = -328.f; break;
		case 6: current.vz = 328.f; break;
		}

		assert(Output::prepareVehiclePosition(current, global) == (fault != 4));
		if (fault == 0 || fault == 2 || fault == 5) {
			assert(!current.v_xy_valid && current.v_z_valid && std::isnan(current.evh));
		} else if (fault == 1 || fault == 3 || fault == 6) {
			assert(current.v_xy_valid && !current.v_z_valid && std::isnan(current.evv));
		}
		assert(std::isfinite(current.heading));
		assert(!current.v_xy_valid || !current.v_z_valid || !current.heading_good_for_control);
		const float speeds[]{current.vx, current.vy, current.vz};

		for (float speed : speeds) {
			assert(speed * 100.f >= -32768.f && speed * 100.f <= 32767.f);
			volatile int16_t wire = static_cast<int16_t>(speed * 100.f);
			(void)wire;
		}

		current = state;
		assert(Output::prepareVehiclePosition(current, global));
		assert(current.vxy_reset_counter == 3 && fabsf(current.vx - 1.f) < 1.e-6f);
	}

	current = state;
	current.vx = 327.67f;
	current.vy = -327.68f;
	assert(Output::prepareVehiclePosition(current, global));
	assert(current.v_xy_valid && current.vx == 327.67f && current.vy == -327.68f);
	assert(static_cast<int16_t>(current.vx * 100.f) == 32767);
	assert(static_cast<int16_t>(current.vy * 100.f) == -32768);

	global.lat_lon_valid = false;
	assert(!Output::prepareVehiclePosition(current, global));
	global.lat_lon_valid = true;
	global.alt = NAN;
	assert(!Output::prepareVehiclePosition(current, global));
	puts("PASS position loss/recovery, invalid velocities, heading and pending integer conversion");
}
