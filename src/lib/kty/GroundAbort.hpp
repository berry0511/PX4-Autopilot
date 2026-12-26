#pragma once

#include <cmath>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/kty_hold_transition.h>
#include <uORB/topics/kty_flight_state.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>

namespace kty
{
// Evidence for the descent-intent clause ONLY. Never declares landing.
// Losing continuity after leaving native landed state forfeits this exception.
class GroundAbort
{
public:
	bool update(uint64_t now, bool armed, bool landed, bool calm, const vehicle_status_s &v,
		    const vehicle_local_position_s &p, const kty_flight_state_s &flight, const actuator_motors_s &m,
		    const kty_hold_transition_s &proof)
	{
		const bool ramp = v.nav_state == v.NAVIGATION_STATE_AUTO_TAKEOFF;
		const bool hold = v.nav_state == v.NAVIGATION_STATE_AUTO_LOITER;

		// A failed powered attempt cannot establish a second reference,
		// even while native landed is still true during spool-up.
		if (ramp && v.nav_state_timestamp <= _retired) { return false; }

		if (_arm != v.armed_time || !_last || _last > now || now - _last > 50000) {
			invalidate();
			if (ramp && v.nav_state_timestamp <= _retired) { return false; }
		}

		const auto fresh = [&](uint64_t stamp, uint64_t published) {
			return stamp > v.armed_time && stamp <= published && published <= now && now - stamp < 50000;
		};

		const auto reject = [&]() {
			invalidate();

			if (ramp && armed && v.armed_time && v.nav_state_timestamp <= now
			    && m.timestamp_sample > v.armed_time && m.timestamp_sample > v.nav_state_timestamp) {
				for (unsigned i = 0; i < 4; ++i) {
					if (m.control[i] > 0.f && v.nav_state_timestamp > _retired) { _retired = v.nav_state_timestamp; }
				}
			}

			return false;
		};

		if (!armed || !v.armed_time || v.arming_state != v.ARMING_STATE_ARMED || v.takeoff_time || v.failsafe
		    || v.nav_state_user_intention != v.nav_state || (!ramp && !hold)
		    || !v.nav_state_timestamp || v.nav_state_timestamp > v.timestamp || v.timestamp > now
		    || now - v.timestamp > 750000 || !calm || flight.airborne || flight.landing_idle
		    || !fresh(flight.timestamp_sample, flight.timestamp) || !fresh(m.timestamp_sample, m.timestamp)
		    || !fresh(p.timestamp_sample, p.timestamp) || m.reversible_flags
		    || flight.timestamp_sample > m.timestamp_sample + 20000 || m.timestamp_sample > flight.timestamp_sample + 20000
		    || p.timestamp_sample > m.timestamp_sample + 20000 || m.timestamp_sample > p.timestamp_sample + 20000
		    || !p.xy_valid || !p.z_valid || !p.v_xy_valid || !p.v_z_valid
		    || !(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) && fabsf(p.vz) < .12f && hypotf(p.vx, p.vy) < .15f)
		    || (p.dist_bottom_valid && !(p.dist_bottom >= 0.f && p.dist_bottom < .25f))) {
			return reject();
		}

		bool idle = true;
		bool driven = true;

		for (unsigned i = 0; i < 4; ++i) {
			if (!(m.control[i] >= 0.f && m.control[i] <= 1.f)) {
				return reject();
			}

			idle &= m.control[i] <= 0.f;
			driven &= m.control[i] > 0.f;
		}

		if (!_arm || (ramp && _entry != v.nav_state_timestamp)) {
			invalidate();

			if (!ramp || !landed || v.nav_state_timestamp <= _retired) { return reject(); }

			_arm = v.armed_time;
			_entry = v.nav_state_timestamp;
			_z = p.z;
			_reset = p.z_reset_counter;
			_xy = p.xy_reset_counter;
			_vz = p.vz_reset_counter;
			_vxy = p.vxy_reset_counter;
			_reference = p.ref_timestamp;
		}

		if (_reset != p.z_reset_counter || _xy != p.xy_reset_counter || _vz != p.vz_reset_counter
		    || _vxy != p.vxy_reset_counter || _reference != p.ref_timestamp || !(fabsf(p.z - _z) < .12f)) {
			return reject();
		}

		_last = now;

		if (ramp) {
			_driven |= driven && m.timestamp_sample > _entry;
			return false;
		}

		if (!_driven || proof.timestamp != v.nav_state_timestamp || proof.armed_time != _arm
		    || proof.previous_timestamp != _entry || v.nav_state_timestamp <= _entry || (_hold && _hold != v.nav_state_timestamp)) {
			return reject();
		}

		_hold = v.nav_state_timestamp;

		if (m.timestamp_sample <= _hold || flight.timestamp_sample <= _hold || p.timestamp_sample <= _hold) {
			return false;
		}

		if (!idle) {
			return reject();
		}

		// Native ground_contact, maybe_landed and landed still have to mature.
		return true;
	}

private:
	void invalidate()
	{
		const uint64_t retired = _driven && _entry > _retired ? _entry : _retired;
		*this = {};
		_retired = retired;
	}

	uint64_t _retired{};
	uint64_t _arm{}, _last{}, _entry{}, _hold{};
	float _z{};
	uint64_t _reference{};
	uint8_t _reset{}, _xy{}, _vz{}, _vxy{};
	bool _driven{};
};
}
