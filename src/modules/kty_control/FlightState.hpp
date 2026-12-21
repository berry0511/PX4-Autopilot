#pragma once

#include <lib/kty/Timing.hpp>
#include "ObserverSection.hpp"
#include <stdint.h>

namespace kty
{
// Ordinary enabled 4X path. Internal MAX control state, never an arming decision.
class FlightState
{
public:
	struct Flags {
		bool airborne{}, pre_rp{}, pre_yaw{}, crash{};
	};

	FlightState()
	{
		_low.lowpass(Timing::control_hz, 1.5, .125);
		_high.lowpass(Timing::control_hz, 1.5, .375);
		_lean.lowpass(Timing::control_hz, 5.);
	}

	const Flags &flags() const { return _flags; }

	bool update(double collective, double hover, double acceleration, double cosine,
		    double roll, double pitch, double yaw, double angle_error, double rate_error)
	{
		if (!(collective >= 0. && collective <= 100.) || !std::isfinite(hover)
		    || !std::isfinite(acceleration) || !std::isfinite(cosine)
		    || !std::isfinite(roll) || !std::isfinite(pitch) || !std::isfinite(yaw)
		    || !std::isfinite(angle_error) || !std::isfinite(rate_error)) {
			return false;
		}

		const double up = _high.apply(_low.apply(acceleration));
		const double lean = _lean.apply(cosine);

		if (!std::isfinite(up) || !std::isfinite(lean)) {
			return false;
		}

		if (!_flags.airborne) {
			_ground_count = 0;

			if (collective > 2.5) {
				constexpr double threshold = 10. * (M_PI / 180.);
				_flags.pre_rp |= roll * roll + pitch * pitch > threshold * threshold;
				_flags.pre_yaw |= fabs(yaw) > threshold;

				if (up > 20.) {
					_flags.airborne = _flags.pre_rp = _flags.pre_yaw = true;
				}
			}

		} else if (hover < 2. && lean > 0. && fabs(up) < 35.) {
			if (++_ground_count >= Timing::control_hz) {
				_flags = {};
			}

		} else {
			_ground_count = 0;
		}

		if (_flags.airborne && angle_error > 30. * (M_PI / 180.) && rate_error > .3 && collective > 5.) {
			if (_crash_count < Timing::control_hz) {
				++_crash_count;
			}

		} else {
			_crash_count = 0;
		}

		_flags.crash = _crash_count == Timing::control_hz;
		return true;
	}

private:
	ObserverSection _low{}, _high{}, _lean{};
	Flags _flags{};
	uint16_t _ground_count{}, _crash_count{};
};
}
