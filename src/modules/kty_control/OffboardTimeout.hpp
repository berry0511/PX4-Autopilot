#pragma once

#include "QuadRateLoop.hpp"

namespace kty
{
// Numerical mode step before message dispatch. No RC override or navigation command in progress.
class OffboardTimeout
{
public:
	struct Refresh {
		bool z{}, yaw{}, xy{};
	};

	struct Decision {
		bool lock_z{}, lock_yaw{}, lock_xy{}, request_rtl{};

		// Apply before the current message: a later setter may replace a lock.
		void apply(HeightControl::Input &z, QuadRateLoop::AngleTarget &angles, HorizontalControl::Input &xy) const
		{
			if (lock_z) {
				z.command = HeightControl::Command::Lock;
			}

			if (lock_yaw) {
				angles.yaw_command = AngleTracker::YawCommand::Lock;
			}

			if (lock_xy) {
				xy.command = HorizontalControl::Command::Lock;
			}
		}
	};

	void enter(uint64_t now)
	{
		_last = _z = _yaw = _xy = now;
		_active = true;
	}

	bool step(uint64_t now, bool rc_available, Refresh message, Decision &out)
	{
		out = {};

		if (!_active || now < _last) {
			_active = false;
			return false;
		}

		_last = now;
		out.lock_z = now - _z > 1000000;
		out.lock_yaw = now - _yaw > 1000000;
		out.lock_xy = now - _xy > 1000000;

		if (!rc_available && now - _z > 2000000 && now - _xy > 2000000) {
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

private:
	uint64_t _last{}, _z{}, _yaw{}, _xy{};
	bool _active{};
};
}
