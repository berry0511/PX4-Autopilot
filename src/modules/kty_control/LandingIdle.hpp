#pragma once

#include <cmath>
#include <cstdint>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/vehicle_land_detected.h>

namespace kty
{
// This is a restriction on KTY allocation requests, never an arming or
// landing decision. A fresh takeoff demand can end idle within one arm.
struct LandingIdle {
	uint64_t epoch{}, airborne_stamp{}, last{}, since{}, captured_at{};
	uint8_t mode{};
	uint64_t blind_not_landed{}, blind_entry{}, handover_commit{};

	// Called only after successful publication during a live inertial
	// descent. At entry, the latest native report may already be
	// provisional. It cannot authorize idle, even on repeated reads.
	void commitBlind(uint64_t published, uint64_t arm, uint64_t lift, uint64_t entry,
			 const vehicle_land_detected_s &land)
	{
		blind_entry = entry;
		handover_commit = 0;
		if (arm && entry >= arm && published > entry && lift > arm && land.timestamp > lift
		    && land.timestamp <= entry && published - land.timestamp < 1250000
		    && land.maybe_landed && !land.landed && !land.freefall && !land.at_rest && !land.ground_contact) {
			handover_commit = published;
		}
	}

	// Committed in-air descent and observed native landing are independent.
	// A slow land report must never act as a control heartbeat.
	bool continuing(uint64_t arm, uint64_t lift, uint64_t entry, uint64_t sent) const
	{
		return arm && entry >= arm && entry == blind_entry && lift > arm && lift <= sent && !active(arm);
	}

	static bool authorized(bool failsafe, uint8_t intended, uint8_t actual)
	{
		return !failsafe && intended == actual;
	}

	// Stable land reports arrive at 1 Hz. The current report may predate
	// idle capture: do not require a second touchdown or stillness dwell.
	static bool landed(uint64_t now, const vehicle_land_detected_s &land)
	{
		return land.landed && land.timestamp && land.timestamp <= now && now - land.timestamp < 1250000;
	}

	bool active(uint64_t arm) const { return captured_at && arm == epoch; }
	// A mode change, neutral stick, or stale demand alone must not
	// re-enable differential thrust on the ground.
	bool freshDemand(uint64_t arm, uint64_t sample, uint64_t demand) const
	{
		return active(arm) && demand > captured_at && demand <= sample;
	}

	bool release(uint64_t arm, uint64_t sample, uint64_t demand)
	{
		if (!freshDemand(arm, sample, demand)) { return false; }
		*this = {};
		return true;
	}

	// A failed pair cannot release equal idle. Keep the existing
	// conservative capture semantics even if publication fails.
	void commitAttempt(const LandingIdle &candidate, uint64_t arm, bool published)
	{
		if (published || !active(arm) || candidate.active(arm)) { *this = candidate; }
	}

	void interrupt() { last = since = 0; }

	static bool lowStick(const manual_control_setpoint_s &m, uint64_t now, uint64_t timeout)
	{
		// PX4 owns source selection. Re-publication must not refresh the
		// sample time or finish the descent dwell on a stale input.
		return m.valid && m.timestamp_sample && m.timestamp_sample <= now && now - m.timestamp_sample < timeout
		       && m.throttle >= -1.f && m.throttle < -.5f
		       && fabsf(m.roll) < .1f && fabsf(m.pitch) < .1f && fabsf(m.yaw) < .1f;
	}

	// No VZ: PX4 can confirm landed via its minimum-thrust hysteresis
	// without ground_contact. vertical_movement then means unknown.
	// Require an actual transition after lift in this DESCEND activation.
	bool blindTouchdown(uint64_t sample, uint64_t arm, uint64_t lift, uint64_t entry,
			    const vehicle_land_detected_s &land, bool in_flight_descent, double throttle, double rate)
	{
		if (active(arm)) { return true; }

		if (!arm || lift <= arm || entry < arm || land.timestamp <= entry || land.timestamp <= lift
		    || land.timestamp > sample || sample - land.timestamp >= 1250000 || land.freefall) {
			return false;
		}

		// The minimum-thrust hysteresis can predate this mode. A
		// provisional report is evidence only that landed was FALSE,
		// and only after a live descent was published in this epoch.
		if (in_flight_descent && !land.landed && !land.ground_contact && !land.at_rest
		    && (!land.maybe_landed || blind_entry == entry)) {
			blind_not_landed = land.timestamp;
		}

		const bool transition = blind_not_landed > entry && blind_not_landed > lift && blind_not_landed < land.timestamp;
		const bool crossed = blind_entry == entry && handover_commit > entry && handover_commit > lift
				     && land.timestamp > handover_commit && sample - handover_commit < 1250000;

		if ((!transition && !crossed) || !land.landed || !land.maybe_landed || !land.at_rest || !land.has_low_throttle
		    || land.horizontal_movement || land.rotational_movement
		    || !(rate >= 0. && rate < .15 && throttle >= 0. && throttle < 15.)) {
			return false;
		}

		epoch = arm;
		captured_at = sample;
		return true;
	}

	bool update(uint64_t sample, uint64_t arm, uint64_t lift, uint8_t nav, const vehicle_land_detected_s &land,
		    bool airborne, uint64_t descent_sample, double throttle, double vz, double rate, uint64_t hold_entry = 0)
	{
		if (active(arm)) { return true; }

		if (epoch != arm) {
			captured_at = 0;
			epoch = arm;
			airborne_stamp = 0;
			interrupt();
		}

		const bool fresh = arm && arm < lift && lift <= land.timestamp && land.timestamp <= sample
				   && sample - land.timestamp < 1250000 && !land.freefall;

		if (fresh && airborne && !land.ground_contact && !land.maybe_landed && !land.landed) {
			airborne_stamp = land.timestamp;
		}

		// An explicit HOLD has no descent input. Require a new in-air
		// report and a later native landing in this same HOLD instead.
		const bool rechecked = hold_entry > lift && airborne_stamp > hold_entry && !land.in_descend
				       && land.at_rest && airborne && !descent_sample && land.timestamp <= sample
				       && sample - land.timestamp < 100000;

		if (!fresh || airborne_stamp < lift || airborne_stamp >= land.timestamp || !land.landed
		    || !land.maybe_landed || !land.ground_contact || !land.has_low_throttle
		    || (!rechecked && (!land.in_descend || !descent_sample))
		    || land.horizontal_movement || land.vertical_movement || land.rotational_movement
		    || !(throttle >= 0. && throttle < 15. && fabs(vz) < .12 && rate >= 0. && rate < .15)) {
			interrupt();
			return false;
		}

		if (!last || sample <= last || sample - last > 30000 || nav != mode) { since = sample; }
		last = sample;
		mode = nav;
		// Outside a verified HOLD, require a new descent input at the deadline.
		// A repeated, still-fresh manual sample cannot complete the dwell.
		if (sample - since < 150000 || (rechecked ? land.timestamp : descent_sample) < since + 150000) { return false; }
		captured_at = sample;
		return true;
	}
};
}
