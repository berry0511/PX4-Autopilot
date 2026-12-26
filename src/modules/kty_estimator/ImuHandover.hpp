#pragma once

#include <lib/kty/Timing.hpp>
#include <matrix/math.hpp>
#include <cstring>
#include <uORB/topics/kty_imu.h>

namespace kty
{
// One standby pair, not two independently voted axes. The current IMU
// is still integrated by VehicleIMU. Never advance an uncovered clock.
class ImuHandover
{
public:
	static constexpr uint64_t period = Timing::period_us;

	static bool same(const vehicle_imu_s &a, const vehicle_imu_s &b)
	{
		return a.gyro_device_id == b.gyro_device_id && a.accel_device_id == b.accel_device_id;
	}

	static bool connected(const kty_imu_s &p, const vehicle_imu_s &last, uint64_t accel_end)
	{
		return p.imu.timestamp_sample > last.timestamp_sample && p.accel_end > accel_end
		       && p.imu.timestamp_sample - last.timestamp_sample == p.imu.delta_angle_dt
		       && p.accel_end - accel_end == p.imu.delta_velocity_dt;
	}

	static bool duplicate(const kty_imu_s &p, const vehicle_imu_s &last, uint64_t accel_end)
	{
		const auto &m = p.imu;
		if (p.data_gap || !same(m, last) || m.timestamp_sample != last.timestamp_sample || p.accel_end != accel_end
		    || m.delta_angle_dt != last.delta_angle_dt || m.delta_velocity_dt != last.delta_velocity_dt
		    || m.delta_angle_clipping || m.delta_velocity_clipping
		    || m.gyro_calibration_count != last.gyro_calibration_count
		    || m.accel_calibration_count != last.accel_calibration_count) { return false; }

		return memcmp(m.delta_angle, last.delta_angle, sizeof(m.delta_angle)) == 0
		       && memcmp(m.delta_velocity, last.delta_velocity, sizeof(m.delta_velocity)) == 0;
	}

	static bool usable(const kty_imu_s &p, uint64_t now)
	{
		const auto &m = p.imu;
		return !p.data_gap && m.gyro_device_id && m.accel_device_id && m.timestamp && m.timestamp <= now
		       && m.timestamp_sample <= m.timestamp && p.accel_end <= m.timestamp
		       && m.delta_angle_dt && m.delta_velocity_dt && m.delta_angle_dt <= 2 * period
		       && m.delta_velocity_dt <= 2 * period && m.timestamp_sample > m.delta_angle_dt
		       && p.accel_end > m.delta_velocity_dt && !m.delta_angle_clipping && !m.delta_velocity_clipping
		       && matrix::Vector3f(m.delta_angle).isAllFinite() && matrix::Vector3f(m.delta_velocity).isAllFinite();
	}

	void clear() { _count = 0; _since = _match = 0; }

	// After take(), the estimator integrates the joined interval, but the
	// sensor can only replay its own unmodified tail. Retain that identity
	// independently of the buffer now being filled by the opposite IMU.
	void finishHandover()
	{
		_raw_tail = recent(0).imu;
		clear();
	}

	bool replayed(const kty_imu_s &p, const vehicle_imu_s &last, uint64_t accel_end) const
	{
		const bool joined = _raw_tail.timestamp_sample == last.timestamp_sample && same(_raw_tail, last);
		return duplicate(p, joined ? _raw_tail : last, accel_end);
	}

	void observe(const kty_imu_s &p, const vehicle_imu_s &last, uint64_t accel_end, uint64_t now)
	{
		const auto &m = p.imu;

		if (!usable(p, now) || !last.timestamp_sample || !accel_end || !last.delta_angle_dt || !last.delta_velocity_dt
		    || m.gyro_device_id == last.gyro_device_id || m.accel_device_id == last.accel_device_id
		    || now - m.timestamp_sample > Timing::pair_age_us || now - p.accel_end > Timing::pair_age_us) {
			clear();
			return;
		}

		if (_count) {
			const auto &prev = recent(0);

			if (!connected(p, prev.imu, prev.accel_end) || p.sequence != prev.sequence + 1u || !same(m, prev.imu)
			    || m.gyro_calibration_count != prev.imu.gyro_calibration_count
			    || m.accel_calibration_count != prev.imu.accel_calibration_count) {
				clear();
			}
		}

		_buffer[_write] = p;
		_write = (_write + 1) % depth;
		if (_count < depth) { ++_count; }

		if (!close(m.timestamp_sample, last.timestamp_sample) || !close(p.accel_end, accel_end)) { return; }

		if (!consistent(m, last)) {
			_since = _match = 0;
			return;
		}

		if (!_match || m.timestamp_sample - _match > 3 * period) { _since = m.timestamp_sample; }

		_match = m.timestamp_sample;
	}

	bool requested(uint32_t gyro, uint32_t accel) const
	{
		return _count && recent(0).imu.gyro_device_id == gyro && recent(0).imu.accel_device_id == accel;
	}

	bool qualified(uint64_t now) const
	{
		return _count && _since && _match >= _since && _match - _since >= 100000
		       && now >= _match && now - _match <= 4 * period;
	}

	bool take(const vehicle_imu_s &last, uint64_t accel_end, uint64_t now, kty_imu_s &out) const
	{
		if (!qualified(now)) { return false; }

		const auto &tail = recent(0);
		const uint64_t gyro = tail.imu.timestamp_sample;
		const uint64_t accel = tail.accel_end;

		if (gyro <= last.timestamp_sample || accel <= accel_end || now < gyro || now < accel
		    || now - gyro > Timing::pair_age_us || now - accel > Timing::pair_age_us
		    || gyro - last.timestamp_sample > 3 * period || accel - accel_end > 3 * period
		    || gyro - last.timestamp_sample < period / 2 || accel - accel_end < period / 2) {
			return false;
		}

		out = tail;
		auto &m = out.imu;
		m.delta_angle_dt = gyro - last.timestamp_sample;
		m.delta_velocity_dt = accel - accel_end;
		matrix::Vector3f angle{}, velocity{};
		uint64_t g = gyro, a = accel;

		// Each retained pair is contiguous on both clocks. Partition
		// only the overlapping packet using its measured mean rate.
		for (unsigned i = 0; i < _count && (g > last.timestamp_sample || a > accel_end); ++i) {
			const auto &v = recent(i).imu;
			if (!consistent(v, last)) { return false; }
			add(angle, v.delta_angle, g, last.timestamp_sample, v.delta_angle_dt);
			add(velocity, v.delta_velocity, a, accel_end, v.delta_velocity_dt);
		}

		if (g != last.timestamp_sample || a != accel_end || !angle.isAllFinite() || !velocity.isAllFinite()) {
			return false;
		}

		angle.copyTo(m.delta_angle);
		velocity.copyTo(m.delta_velocity);
		return true;
	}

private:
	static bool close(uint64_t a, uint64_t b) { return a > b ? a - b <= 2 * period : b - a <= 2 * period; }

	static bool consistent(const vehicle_imu_s &a, const vehicle_imu_s &b)
	{
		// FRD, SI. Bounds from PX4's default preflight consistency limits.
		const auto rate = [](const float *v, uint32_t dt) { return matrix::Vector3f(v) * (1.e6f / float(dt)); };
		return (rate(a.delta_angle, a.delta_angle_dt) - rate(b.delta_angle, b.delta_angle_dt)).norm() <= .25f
		       && (rate(a.delta_velocity, a.delta_velocity_dt) - rate(b.delta_velocity, b.delta_velocity_dt)).norm() <= .7f;
	}

	static void add(matrix::Vector3f &sum, const float *v, uint64_t &end, uint64_t start, uint32_t dt)
	{
		if (end <= start) { return; }

		const uint64_t span = end - start < dt ? end - start : dt;
		sum += matrix::Vector3f(v) * (float(span) / float(dt));
		end -= span;
	}

	static constexpr unsigned depth = 4;
	const kty_imu_s &recent(unsigned i) const { return _buffer[(_write + depth - 1 - i) % depth]; }
	vehicle_imu_s _raw_tail{};
	kty_imu_s _buffer[depth]{};
	unsigned _write{}, _count{};
	uint64_t _since{}, _match{};
};
}
