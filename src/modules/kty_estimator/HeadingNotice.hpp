#pragma once
#include <uORB/topics/vehicle_status.h>

namespace kty
{
// Report only; never requests a mode, changes the propagation horizon or drives a controller.
struct HeadingNotice {
	using V = vehicle_status_s;
	enum Code { None, Lost, Restored, Altitude, Descend, Recovered };
	uint64_t lost{}, good{}, session{};
	bool warned{}, fallback{};
	uint8_t reported{};

	Code update(uint64_t now, const V &v, bool aided, bool xy)
	{
		if (!v.timestamp || v.timestamp > now || now - v.timestamp > 2000000) {
			good = lost = 0;
			return None;
		}

		if (v.arming_state != V::ARMING_STATE_ARMED || !v.armed_time || v.armed_time != session) {
			*this = {};
			session = v.armed_time;

			if (v.arming_state != V::ARMING_STATE_ARMED || !session) { return None; }
		}

		const bool wants_position = v.nav_state_user_intention == V::NAVIGATION_STATE_POSCTL;
		const bool position = v.nav_state == V::NAVIGATION_STATE_POSCTL;
		const bool altitude = v.nav_state == V::NAVIGATION_STATE_ALTCTL;
		const bool descending = v.nav_state == V::NAVIGATION_STATE_DESCEND;

		if (!wants_position) {
			reported = 0;
			fallback = false;
		}

		if (wants_position && (altitude || descending) && v.failsafe) {
			good = 0;
			fallback = true;

			if (reported != v.nav_state) {
				reported = v.nav_state;
				return altitude ? Altitude : Descend;
			}
		}

		if (!aided) {
			good = 0;

			if (!lost) { lost = now; }

			if (!warned && !fallback && now - lost >= 1000000) {
				warned = true;
				return Lost;
			}

		} else {
			lost = 0;

			if (fallback && (!xy || !position || v.failsafe)) {
				good = 0;
				return None;
			}

			if (!good) { good = now; }

			if (now - good >= 1000000 && (warned || fallback)) {
				const Code code = fallback ? Recovered : Restored;
				warned = fallback = false;
				reported = 0;
				return code;
			}
		}

		return None;
	}
};
}
