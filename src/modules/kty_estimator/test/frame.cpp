#include "Frame.hpp"
#include <cassert>
#include <cstdio>
int main()
{
	kty::FrameBuilder b;
	sensor_combined_s s{};
	sensor_selection_s id{};
	kty_imu_frame_s f{};
	id.timestamp = 1;
	id.gyro_device_id = 7;
	id.accel_device_id = 8;
	s.timestamp = 200000;
	s.gyro_integral_dt = 2000;
	s.accelerometer_integral_dt = 3000;
	s.accelerometer_timestamp_relative = -150;
	s.gyro_rad[0] = 2;
	s.accelerometer_m_s2[1] = -10;
	uint32_t gen = UINT32_MAX;
	auto push = [&]() { return b.build(s, id, gen++, s.timestamp + 500, f); };
	assert(push() && f.timestamp_accel == 199850 && f.epoch == 1);
	assert(fabsf(f.delta_angle[0] - .004f) < 1e-7f && fabsf(f.delta_velocity[1] + .03f) < 1e-7f);
	s.timestamp += 2000;
	assert(push() && f.missed == 0 && f.epoch == 1);
	assert(fabsf(f.relative_q[1] - .004f) < 1e-6f);
	assert(!push());
	s.timestamp -= 100;
	assert(!push());
	s.timestamp += 2100;
	assert(push() && f.epoch == 2 && f.rejected == 2);
	assert(fabsf(f.relative_q[1] - .002f) < 1e-6f);
	s.timestamp += 2000;
	gen += 3;
	assert(push() && f.missed == 3 && f.epoch == 3);
	id.gyro_device_id++;
	s.timestamp += 2000;
	assert(push() && f.epoch == 4);
	s.accel_calibration_count++;
	s.timestamp += 2000;
	assert(push() && f.epoch == 5);
	s.timestamp += 2000;
	auto good = s;
	s.gyro_rad[0] = NAN;
	assert(!push());
	s = good;
	s.accelerometer_m_s2[1] = INFINITY;
	assert(!push());
	s = good;
	s.gyro_clipping = 1;
	assert(!push());
	s = good;
	s.gyro_integral_dt = 0;
	assert(!push());
	s = good;
	s.accelerometer_timestamp_relative = INT32_MAX;
	assert(!push());
	s.accelerometer_timestamp_relative = INT32_MIN;
	assert(!push());
	s.accelerometer_timestamp_relative = 501;
	assert(!push());
	s = good;
	assert(!b.build(s, id, gen++, s.timestamp + 100001, f));
	assert(!b.build(s, id, gen++, s.timestamp - 1, f));
	assert(f.epoch == 5);
	assert(push() && f.epoch == 6 && f.rejected == 11);
	puts("PASS: independent dt, relative time, generation wrap, loss, reorder, source/calibration, invalid data and recovery");
}
