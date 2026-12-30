#pragma once

#include "HeadingFrames.hpp"
#include "DelayedSample.hpp"
#include <lib/ringbuffer/TimestampedRingBuffer.hpp>

namespace kty
{
// MAX horizontal motion reference. Both TD4 inputs are cm/s², BOTH
// observations are their first derivative (cm/s³), not filtered acceleration.
// The inertial history is in the magnetic ENU frame before absolute alignment.
class MotionHeading
{
	using V = matrix::Vector3d;
	struct Sample {
		uint64_t time_us;
		double east, north;
	};

	TimestampedRingBuffer<Sample, 224> _history;
	TrackingDifferentiator _imu{}, _pvt{};
	uint64_t _session{}, _last{}, _start{}, _receipt{};
	V _velocity{};

public:
	double weight{}, residual{}, imu_rate{}, pvt_rate{};
	uint64_t last_update{};
	uint32_t updates{};

	void interrupt()
	{
		if (_session) {
			_history.reset();
			_imu = {};
			_pvt = {};
			_session = _last = _receipt = 0;
		}

		weight = residual = imu_rate = pvt_rate = 0.;
	}

	// MS_AttitudeHeading +1afe..1b40: reward the qualified motion
	// correction, not a magnetometer re-selection or a held yaw.
	static float recover(float health, double gain_value, double dt)
	{
		return fminf(100.f, static_cast<float>(double(health) + (50. * dt) * fmin(1.5, gain_value)));
	}

	static double gain(double a, double b)
	{
		if (!(a > 30. && b > 30.) || !std::isfinite(a) || !std::isfinite(b)) { return 0.; }

		const double m = fmin(a, b);
		const double match = fmax(0., 1. - fabs(a - b) / m / .3);
		return fmin(1.5, .01 * (m - 20.)) * 1.5 * match * match;
	}

	// The qualified receiver can arrive after the IMU sample being processed.
	// Wait for a covering tick, then difference exactly once. Never use a
	// velocity from before admission, including the first tick after liftoff.
	void observe(HeadingFrames &frames, uint64_t sample, uint64_t session, double dt, double delay,
		     const V &specific, uint64_t stamp, const V &velocity, bool flying, bool live)
	{
		if (!flying || !stamp || !session || !sample || !velocity.isAllFinite() || !(dt > 0. && dt <= .02)
		    || (_receipt && stamp < _receipt) || (stamp > sample && stamp - sample > 20000)) {
			interrupt();
			return;
		}

		if (_session != session || sample <= _last || sample - _last > 20000) {
			interrupt();
		}

		if (sample >= stamp && sample - stamp > 250000) {
			interrupt();
			return;
		}

		V impulse{};

		if (_session && stamp >= _start && stamp <= sample && stamp != _receipt) {
			if (_receipt && stamp - _receipt <= 250000) {
				impulse = (velocity - _velocity) * (1. / dt);

			} else if (_receipt) {
				interrupt();
				return;
			}

			_velocity = velocity;
			_receipt = stamp;
		}

		step(frames, sample, session, dt, delay, specific, impulse, flying, live && stamp <= sample && _receipt);
	}

	void step(HeadingFrames &frames, uint64_t now, uint64_t session, double dt, double delay,
		  const V &specific, const V &impulse, bool flying, bool live = true)
	{
		if (!flying || !session || !now || !(dt > 0. && dt <= .02) || !(delay >= 0. && delay <= .25)
		    || !frames.magnetic_seeded || frames.dao_connected || !specific.isAllFinite() || !impulse.isAllFinite()) {
			interrupt();
			return;
		}

		if (_session != session || now <= _last || now - _last > 20000) {
			interrupt();
			_session = session;
			_start = now;
		}

		_last = now;
		weight = residual = imu_rate = pvt_rate = 0.;

		if (!_imu.update(specific, dt, 2.) || !_pvt.update(impulse, dt, 2.)) {
			interrupt();
			return;
		}

		_history.push({now, _imu.rate(0), _imu.rate(1)});
		if (!live || now - _start < 3000000ULL) { return; }

		const auto slot = [&](unsigned lag) {
			return (_history.get_newest_index() + _history.kSize - lag) % _history.kSize;
		};
		const unsigned count = _history.entries();
		const unsigned lag = delayedSample(count, delay, [&](unsigned n) { return now - _history[slot(n)].time_us; });
		if (lag == count) { return; }

		const auto index = slot(lag);
		const auto &past = _history[index];
		if (past.time_us > now || fabs((now - past.time_us) * 1.e-6 - delay) > fmax(2. * dt, .02)) { return; }

		const auto &v = _pvt.rate;
		imu_rate = sqrt(past.east * past.east + past.north * past.north);
		pvt_rate = sqrt(v(0) * v(0) + v(1) * v(1));
		weight = gain(imu_rate, pvt_rate);
		if (!(weight > 0.)) { return; }

		// Convert ENU to NED before undoing the current absolute factor.
		const V local = frames.absolute.rotateVectorInverse(V{v(1), v(0), 0.});
		residual = atan2(local(0), local(1)) - atan2(past.north, past.east);
		if (residual > M_PI) { residual -= 2. * M_PI; }
		if (residual < -M_PI) { residual += 2. * M_PI; }

		if (!std::isfinite(residual)) {
			interrupt();
			return;
		}

		const double delta = fmax(-.8, fmin(.8, residual)) * weight * dt;
		frames.motion_enu = remainder(frames.motion_enu + delta, 2. * M_PI);
		frames.absolute = HeadingFrames::up(delta) * frames.absolute;
		frames.absolute.normalize();
		frames.health = recover(frames.health, weight, dt);
		++updates;
		last_update = now;
	}
};
} // namespace kty
