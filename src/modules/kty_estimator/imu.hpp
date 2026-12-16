#pragma once

#include <cmath>
#include <matrix/math.hpp>
#include <uORB/topics/vehicle_imu.h>
#include <uORB/topics/sensor_selection.h>

namespace kty
{
inline bool selected(const vehicle_imu_s &s, const sensor_selection_s &ids)
{
	return s.gyro_device_id && s.accel_device_id && s.gyro_device_id == ids.gyro_device_id
	       && s.accel_device_id == ids.accel_device_id;
}

inline bool valid(const vehicle_imu_s &s, uint64_t now)
{
	constexpr uint32_t max_age = 100000; // Shadow diagnostics only.
	return s.timestamp_sample && s.timestamp_sample <= now && now - s.timestamp_sample <= max_age
	       && s.delta_angle_dt && s.delta_angle_dt <= max_age && s.delta_velocity_dt && s.delta_velocity_dt <= max_age
	       && !s.delta_angle_clipping && !s.delta_velocity_clipping
	       && matrix::Vector3f{s.delta_angle}.isAllFinite() && matrix::Vector3f{s.delta_velocity}.isAllFinite();
}

inline bool propagate(matrix::Quatf &q, const matrix::Vector3f &delta)
{
	q += q.derivative1(delta);
	const float norm = q.norm();

	if (!std::isfinite(norm) || norm <= 0.f) {
		return false;
	}

	q /= norm;
	return true;
}
}
