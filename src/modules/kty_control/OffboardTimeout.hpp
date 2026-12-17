#pragma once

#include "QuadRateLoop.hpp"
#include "HeadingTarget.hpp"

namespace kty
{
// Numerical mode step before message dispatch. Navigation suppresses timeouts, not clock updates.
class OffboardTimeout
{
public:
	struct Refresh {
		bool z{}, yaw{}, xy{};
	};

	struct Decision {
		bool lock_z{}, lock_yaw{}, lock_xy{}, request_rtl{}, manual{};
		double climb{}, rate{};
		HeadingTarget target{};

		// Apply before the current message: a later setter may replace a lock.
		void apply(HeightControl::Input &z, QuadRateLoop::AngleTarget &angles, HorizontalControl::Input &xy) const
		{
			if (lock_z) {
				z.command = HeightControl::Command::Lock;

			} else if (manual) {
				z.command = HeightControl::Command::Velocity;
				z.goal = climb;
			}

			if (lock_yaw) {
				angles.yaw_command = AngleTracker::YawCommand::Lock;

			} else if (manual) {
				angles.yaw_command = AngleTracker::YawCommand::Rate;
				angles.angles(2) = rate;
			}

			if (lock_xy) {
				xy.command = HorizontalControl::Command::Lock;

			} else if (manual) {
				xy.command = HorizontalControl::Command::Velocity;
				xy.goal = target.velocity;
				xy.roll_limit = target.roll;
				xy.pitch_limit = target.pitch;
			}
		}
	};

	void enter(uint64_t now)
	{
		_last = _manual = _z = _yaw = _xy = now;
		_active = true;
	}

	bool step(uint64_t now, bool rc_available, Refresh message, Decision &out, bool navigating = false)
	{
		out = {};

		if (!_active || now < _last) {
			_active = false;
			return false;
		}

		_last = now;
		out.lock_z = !navigating && now - _z > 1000000;
		out.lock_yaw = !navigating && now - _yaw > 1000000;
		out.lock_xy = !navigating && now - _xy > 1000000;

		if (!navigating && !rc_available && now - _z > 2000000 && now - _xy > 2000000) {
			out.request_rtl = true;
			_active = false;
			return true; // mode switch precedes message handling
		}

		if (message.z) {
			_z = now;
		}

		if (message.yaw) {
			_yaw = now;
		}

		if (message.xy) {
			_xy = now;
		}

		return true;
	}

	struct Receiver {
		bool available{}, inhibit_takeover{};
		float throttle{50.f}, yaw{50.f}, pitch{50.f}, roll{50.f};
		matrix::Vector2<double> velocity_flu{};
		double tracker_yaw{}, alignment{};
	};

	bool validReceiver(uint64_t now, const Receiver &rc) const
	{
		const auto valid = [](float value) { return value >= 0.f && value <= 100.f; };
		return _active && now >= _last && (!rc.available
				|| (valid(rc.throttle) && valid(rc.yaw) && valid(rc.pitch) && valid(rc.roll)));
	}

	// 50 Hz mode branch after ground checks. A manual result consumes this tick and discards the message.
	bool stepReceiver(uint64_t now, const Receiver &rc, Refresh message, Decision &out, bool navigating = false)
	{
		out = {};

		if (!validReceiver(now, rc)) {
			_active = false;
			return false;
		}

		if (!rc.available) {
			_manual = 0;
			return step(now, false, message, out, navigating);
		}

		const auto stick = [](double value) { return value > 55. ? value - 55. : (value < 45. ? value - 45. : 0.); };
		const double throttle = stick(rc.throttle);
		const double pitch = stick(rc.pitch);
		const double roll = stick(rc.roll);
		const auto centered = [](float value) { return value >= 45.f && value <= 55.f; };
		const bool center_z = centered(rc.throttle);
		const bool center_yaw = centered(rc.yaw);
		const bool center_xy = centered(rc.pitch) && centered(rc.roll);

		if (!rc.inhibit_takeover && !(center_z && center_yaw && center_xy)) {
			_manual = now;
		}

		if (now - _manual >= 1500000) {
			return step(now, true, message, out, navigating);
		}

		if (!center_xy) {
			matrix::Vector2<double> error = rc.velocity_flu / 30. - matrix::Vector2<double>{pitch, -roll};
			const double magnitude = error.norm();

			if (!std::isfinite(magnitude)) {
				_active = false;
				return false;
			}

			if (magnitude > 50.) {
				error *= 50. / magnitude;
			}

			const double scale = atan2(12., 980.665);
			out.target = headingTarget({pitch * 30., -roll * 30.}, rc.tracker_yaw, rc.alignment, 1500.,
						   fabs(error(1)) * scale, fabs(error(0)) * scale);

			if (!out.target.valid) {
				_active = false;
				return false;
			}
		}

		_last = now;
		_z = _yaw = _xy = 0; // TIME::set_invalid stores zero; elapsed time is measured from boot.
		out.manual = true;
		out.lock_z = center_z;
		out.lock_yaw = center_yaw;
		out.lock_xy = center_xy;
		out.climb = throttle * (throttle > 0. ? 10. : 8.);
		out.rate = static_cast<double>(50.f - rc.yaw) * (1.6 * M_PI / 180.);
		return true;
	}

private:
	uint64_t _last{}, _manual{}, _z{}, _yaw{}, _xy{};
	bool _active{};
};
}
