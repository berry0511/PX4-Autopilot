#pragma once

#include <lib/kty/Timing.hpp>
#include <cmath>

namespace kty
{
// PX4 schedules wall deadlines. The ESO consumes exactly one nominal step
// per accepted slot. Never infer the freshness of a measurement from a tick.
class ObserverClock
{
public:
	static constexpr uint64_t period = Timing::period_us;
	static constexpr uint64_t max_age = Timing::pair_age_us;
	static constexpr uint64_t progress_limit = 3 * period * Timing::control_divisor + max_age;
	static constexpr uint64_t commit_budget = 250;
	enum class Fault { Input, Continuity, Coverage, Deadline };

	bool due(uint64_t now)
	{
		if (!now || now < _next) { return false; }

		_missed = _next && now - _next >= period;
		_tick = !_next ? now : _next + ((now - _next) / period) * period;
		_next = _tick + period;
		return true;
	}

	template <typename Packet>
	bool accept(const Packet &p, uint64_t now)
	{
		const auto &imu = p.imu;
		const uint64_t g = imu.timestamp_sample, a = p.accel_end;
		const uint64_t dg = imu.delta_angle_dt, da = imu.delta_velocity_dt;
		_fault = Fault::Input;
		if (!p.epoch || p.epoch > g || !dg || !da || g <= dg || a <= da
		    || g > imu.timestamp || a > imu.timestamp || imu.timestamp > p.timestamp || p.timestamp > now
		    || imu.delta_angle_clipping || imu.delta_velocity_clipping || !std::isfinite(p.up_acceleration)) {
			return false;
		}
		for (int i = 0; i < 3; ++i) {
			if (!std::isfinite(p.rate_frd[i])) { return false; }
		}
		_fault = Fault::Continuity;
		if (_gyro && (g - dg != _gyro || a - da != _accel || p.epoch != _epoch)) { return false; }
		_gyro = g;
		_accel = a;
		_epoch = p.epoch;
		return true;
	}

	// A missing tuple is never integrated. Only allow a new, complete
	// pair after an explicit quarantine or one nominal interval in the same epoch.
	template <typename Packet>
	bool singleHole(const Packet &p) const
	{
		const auto &imu = p.imu;
		return _gyro && p.epoch == _epoch && imu.timestamp_sample > _gyro && p.accel_end > _accel
		       && ((p.clip_gyro_start == _gyro && p.clip_accel_start == _accel)
			   || (!p.clip_gyro_start && !p.clip_accel_start
			       && imu.timestamp_sample - _gyro == period + imu.delta_angle_dt
			       && p.accel_end - _accel == period + imu.delta_velocity_dt));
	}

	void invalidate() { _gyro = _accel = _epoch = 0; }
	uint64_t evidence() const { return _gyro < _accel ? _gyro : _accel; }
	bool valid(uint64_t now) const
	{
		return evidence() && _gyro <= now && _accel <= now && now - evidence() <= max_age;
	}
	bool eligible(uint64_t now, uint64_t attempted) const
	{
		return valid(now) && evidence() > attempted && now - evidence() <= max_age - commit_budget;
	}
	bool progressExpired(uint64_t now, uint64_t sent)
	{
		if (!sent || now < sent || now - sent < progress_limit) { return false; }
		_fault = Fault::Deadline;
		return true;
	}
	uint64_t next() const { return _next; }
	uint64_t tick() const { return _tick; }
	bool missed() const { return _missed; }
	Fault fault() const { return _fault; }
private:
	uint64_t _next{}, _tick{}, _gyro{}, _accel{}, _epoch{};
	bool _missed{};
	Fault _fault{};
};
}
