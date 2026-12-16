#pragma once

#include "RelativeRotation.hpp"
#include <cmath>
#include <cstdint>
#include <uORB/topics/kty_imu_frame.h>
#include <uORB/topics/sensor_combined.h>
#include <uORB/topics/sensor_selection.h>

namespace kty
{
// Input boundary only. An epoch break means no propagation across the gap.
class FrameBuilder
{
public:
	bool build(const sensor_combined_s &s, const sensor_selection_s &id, uint32_t generation,
		   uint64_t now, kty_imu_frame_s &out)
	{
		const uint32_t skipped = _seen ? generation - _generation - 1u : 0;
		_generation = generation;
		_seen = true;
		_missed += skipped;
		const int64_t offset = s.accelerometer_timestamp_relative;

		if (!id.gyro_device_id || !id.accel_device_id || !id.timestamp || id.timestamp > now
		    || !s.timestamp || s.timestamp > now || now - s.timestamp > MaxAge
		    || offset == sensor_combined_s::RELATIVE_TIMESTAMP_INVALID
		    || (offset < 0 && uint64_t(-offset) >= s.timestamp)
		    || (offset > 0 && uint64_t(offset) > now - s.timestamp)
		    || !s.gyro_integral_dt || !s.accelerometer_integral_dt
		    || s.gyro_integral_dt > MaxAge || s.accelerometer_integral_dt > MaxAge
		    || s.gyro_clipping || s.accelerometer_clipping) {
			return reject();
		}

		const uint64_t accel = s.timestamp + offset;

		if (now - accel > MaxAge || s.timestamp <= _gyro_time || accel <= _accel_time) {
			return reject();
		}

		kty_imu_frame_s frame{};

		for (int i = 0; i < 3; ++i) {
			if (!std::isfinite(s.gyro_rad[i]) || !std::isfinite(s.accelerometer_m_s2[i])) {
				return reject();
			}

			frame.delta_angle[i] = s.gyro_rad[i] * (s.gyro_integral_dt * 1.e-6f);
			frame.delta_velocity[i] = s.accelerometer_m_s2[i] * (s.accelerometer_integral_dt * 1.e-6f);
		}

		if (_break || skipped || id.gyro_device_id != _gyro || id.accel_device_id != _accel
		    || s.gyro_calibration_count != _gc || s.accel_calibration_count != _ac
		    || s.timestamp - _gyro_time > 2ULL * s.gyro_integral_dt
		    || accel - _accel_time > 2ULL * s.accelerometer_integral_dt) {
			_rotation.reset();
			++_epoch;
		}

		if (!_rotation.step(frame.delta_angle, frame.relative_q)) {
			return reject();
		}

		_break = false;
		_gc = s.gyro_calibration_count;
		_ac = s.accel_calibration_count;
		frame.timestamp = now;
		frame.timestamp_sample = _gyro_time = s.timestamp;
		frame.timestamp_accel = _accel_time = accel;
		frame.gyro_device_id = _gyro = id.gyro_device_id;
		frame.accel_device_id = _accel = id.accel_device_id;
		frame.gyro_dt_us = s.gyro_integral_dt;
		frame.accel_dt_us = s.accelerometer_integral_dt;
		frame.missed = _missed;
		frame.rejected = _rejected;
		frame.epoch = _epoch;
		out = frame;
		return true;
	}

private:
	// Diagnostic limit for shadow capture, not an arming or flight threshold.
	static constexpr uint64_t MaxAge = 100000;
	bool reject() { ++_rejected; _break = true; return false; }
	uint64_t _gyro_time{}, _accel_time{};
	uint32_t _generation{}, _missed{}, _rejected{}, _epoch{}, _gyro{}, _accel{};
	uint8_t _gc{}, _ac{};
	RelativeRotation _rotation;
	bool _seen{}, _break{true};
};
}
