#include "imu.hpp"
#include <cassert>
#include <cstdio>

int main()
{
	vehicle_imu_s s{};
	sensor_selection_s ids{};
	assert(!kty::selected(s, ids));
	ids.gyro_device_id = s.gyro_device_id = 7;
	ids.accel_device_id = s.accel_device_id = 8;
	assert(kty::selected(s, ids));
	ids.accel_device_id++;
	assert(!kty::selected(s, ids));
	s.timestamp_sample = 200000;
	s.delta_angle_dt = s.delta_velocity_dt = 2000;
	assert(kty::valid(s, 200500));
	assert(!kty::valid(s, 199999) && !kty::valid(s, 300001));
	s.delta_angle_clipping = 1;
	assert(!kty::valid(s, 200500));
	s.delta_angle_clipping = 0;
	s.delta_velocity[0] = INFINITY;
	assert(!kty::valid(s, 200500));
	s.delta_velocity[0] = 0;
	s.delta_angle[0] = NAN;
	assert(!kty::valid(s, 200500));
	s.delta_angle[0] = 0;
	s.delta_angle_dt = 0;
	assert(!kty::valid(s, 200500));
	matrix::Quatf q{};
	assert(kty::propagate(q, matrix::Vector3f{.004f, 0.f, 0.f}));
	assert(fabsf(q(1) - .002f) < 1.e-7f);
	assert(!kty::propagate(q, matrix::Vector3f{NAN, 0.f, 0.f}));
	puts("PASS: native IMU selection, freshness, clipping, finite values, dt and matrix propagation");
}
