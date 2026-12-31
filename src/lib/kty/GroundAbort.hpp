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
		    const kty_hold_transition_s &proof, uint64_t previous_land = 0)
	{
		const bool ramp = v.nav_state == v.NAVIGATION_STATE_AUTO_TAKEOFF;
		const bool hold = v.nav_state == v.NAVIGATION_STATE_AUTO_LOITER;

		if (_arm != v.armed_time || !_last || _last > now || now - _last > 50000) {
			invalidate();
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

		// Rejecting stale or retired epochs must also invalidate any live
		// evidence: never bridge a malformed sample into the next HOLD.
		if ((ramp && v.nav_state_timestamp <= _retired)
		    || !armed || !v.armed_time || v.arming_state != v.ARMING_STATE_ARMED || v.failsafe
		    || (v.takeoff_time && (v.takeoff_time <= v.armed_time || v.takeoff_time >= (ramp ? v.nav_state_timestamp : _entry)
					   || v.takeoff_time >= previous_land))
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
			_prior_takeoff = v.takeoff_time;
			_z = p.z;
			_reset = p.z_reset_counter;
			_xy = p.xy_reset_counter;
			_vz = p.vz_reset_counter;
			_vxy = p.vxy_reset_counter;
			_reference = p.ref_timestamp;
		}

		if (_prior_takeoff != v.takeoff_time || _reset != p.z_reset_counter || _xy != p.xy_reset_counter || _vz != p.vz_reset_counter
		    || _vxy != p.vxy_reset_counter || _reference != p.ref_timestamp || !(fabsf(p.z - _z) < .12f)) {
			return reject();
		}

		_last = now;

		if (ramp) {
			// The transition publication may lead the next vehicle_status.
			if (proof.armed_time == _arm && proof.previous_timestamp == _entry && proof.timestamp > _entry
			    && m.timestamp_sample > proof.timestamp && !idle) { return reject(); }

			// The motor sample can also lead BOTH status and proof.
			if (!idle && m.timestamp_sample > _positive) { _positive = m.timestamp_sample; }

			_driven |= driven && m.timestamp_sample > _entry;
			return false;
		}

		if (!_driven || _positive > v.nav_state_timestamp || proof.timestamp != v.nav_state_timestamp || proof.armed_time != _arm
		    || proof.previous_timestamp != _entry || v.nav_state_timestamp <= _entry || (_hold && _hold != v.nav_state_timestamp)) {
			return reject();
		}

		_hold = v.nav_state_timestamp;

		// A new positive allocation is a veto even when the other topics
		// still carry their last pre-HOLD sample.
		if (m.timestamp_sample > _hold && !idle) { return reject(); }

		if (m.timestamp_sample <= _hold || flight.timestamp_sample <= _hold || p.timestamp_sample <= _hold) {
			return false;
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
	uint64_t _positive{}, _prior_takeoff{}, _arm{}, _last{}, _entry{}, _hold{};
	float _z{};
	uint64_t _reference{};
	uint8_t _reset{}, _xy{}, _vz{}, _vxy{};
	bool _driven{};
};

// An explicit HOLD can interrupt LAND between provisional and confirmed
// contact. Never carry the hysteresis itself across the transition: keep
// only the provenance for a bounded, continuously witnessed re-check.
struct HoldContact {
	uint64_t arm{}, approach{}, lift{}, last{}, hold{}, reference{};
	uint8_t xy{}, z{}, vxy{}, vz{};
	uint64_t initial_target{};
	float range{};
	bool ranging{}, started{};

	// Capture this before update(): even a veto clears the context,
	// but cannot allow an old LAND result to survive the first HOLD tick.
	bool crossing(const vehicle_status_s &v) const
	{
		return arm && !hold && v.nav_state == v.NAVIGATION_STATE_AUTO_LOITER;
	}

	bool update(uint64_t now, const vehicle_status_s &v, const vehicle_local_position_s &p,
		    const kty_flight_state_s &flight, const kty_hold_transition_s &proof,
		    bool stable, bool provisional, bool descending, bool neutral, uint64_t thrust, uint64_t target, bool maintaining = false, bool captured = false)
	{
		const auto reject = [&]() { *this = {}; return false; };
		const bool land = v.nav_state == v.NAVIGATION_STATE_AUTO_LAND;
		const uint64_t entry = v.nav_state_timestamp;

		if (!stable || !v.armed_time || v.arming_state != v.ARMING_STATE_ARMED || v.failsafe
		    || v.nav_state_user_intention != v.nav_state || v.takeoff_time <= v.armed_time || v.takeoff_time >= entry
		    || entry > v.timestamp || v.timestamp > now || now - v.timestamp > 750000
		    || (!maintaining && !captured && (!flight.airborne || flight.landing_idle))
		    || flight.timestamp_sample <= v.takeoff_time || flight.timestamp_sample > flight.timestamp
		    || flight.timestamp > now || now - flight.timestamp_sample >= 50000
		    || p.timestamp_sample > p.timestamp || p.timestamp > now || now - p.timestamp_sample >= 50000
		    || thrust > now || now - thrust >= 50000 || !p.xy_valid || !p.z_valid || !p.v_xy_valid || !p.v_z_valid
		    || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)
		    || !(hypotf(p.vx, p.vy) < .15f && fabsf(p.vz) < .3f)
		    || (p.dist_bottom_valid && !(p.dist_bottom >= 0.f && p.dist_bottom < .25f))) {
			return reject();
		}

		if (land) {
			if (!provisional || !descending || thrust <= entry || p.timestamp_sample <= entry
			    || flight.timestamp_sample <= entry) { return reject(); }

			*this = {v.armed_time, entry, v.takeoff_time, now, 0, p.ref_timestamp,
				 p.xy_reset_counter, p.z_reset_counter, p.vxy_reset_counter, p.vz_reset_counter, 0, p.dist_bottom, p.dist_bottom_valid};
			return false;
		}

		if (v.nav_state != v.NAVIGATION_STATE_AUTO_LOITER || v.armed_time != arm || lift != v.takeoff_time
		    || !last || last > now || now - last >= 50000 || entry <= approach || (!maintaining && now - entry >= 3000000)
		    || proof.timestamp != entry || proof.previous_timestamp != approach || proof.armed_time != arm
		    || (hold && hold != entry) || reference != p.ref_timestamp || xy != p.xy_reset_counter || z != p.z_reset_counter
		    || vxy != p.vxy_reset_counter || vz != p.vz_reset_counter) {
			return reject();
		}

		if (p.vz < -.03f || (ranging && (!p.dist_bottom_valid || p.dist_bottom > range + .02f))) {
			return reject();
		}

		if (!ranging && p.dist_bottom_valid) {
			ranging = true;
			range = p.dist_bottom;
		}

		last = now;

		// Already landed AND equal-idle before the handover: there is
		// no descent intent to restart. Maintain only, never establish
		// contact from idle. All motion, freshness and epoch vetoes apply.
		if (captured && flight.landing_idle && fabsf(p.vz) < .12f) {
			hold = entry;
			started = true;
			return true;
		}

		if (!hold) {
			if (now - entry >= 50000) { return reject(); }
			hold = entry;
			return false; // break all three stages, even if post-switch inputs arrived together
		}

		if (target >= entry && target <= now && target - entry < 100000 && !initial_target) {
			initial_target = target;
		}

		if (maintaining && (!started || hold != entry)) { return reject(); }

		if (initial_target && target != initial_target) { return reject(); }

		if (!initial_target || (!neutral && !(maintaining && flight.landing_idle)) || thrust <= entry || p.timestamp_sample <= entry || flight.timestamp_sample <= entry) {
			// A first neutral intent may be published at the mode edge.
			// Wait for its next heartbeat; never count the wait as contact.
			if (started || now - entry >= 100000) { return reject(); }

			return false;
		}

		if (fabsf(p.vz) >= .12f) {
			if (started) { return reject(); }

			return false;
		}

		started = true;
		return true;
	}
};
}
