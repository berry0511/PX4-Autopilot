#pragma once

#include <cmath>
#include <cstdint>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/rc_channels.h>
#include <uORB/topics/input_rc.h>
#include <uORB/topics/vehicle_land_detected.h>

namespace kty
{
// This is a restriction on KTY allocation requests, never an arming or
// landing decision. A fresh takeoff demand can end idle within one arm.
struct LandingIdle {
	uint64_t epoch{}, airborne_stamp{}, last{}, since{}, captured_at{};
	uint8_t mode{}, receiver{}, channels{};
	uint64_t receiver_since{}, blind_not_landed{}, blind_entry{}, handover_commit{};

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

	// rc_channels can update before rc_update accepts the new receiver.
	// A matching old low stick is not evidence of post-change authority.
	bool receiverReady(const input_rc_s &raw, const rc_channels_s &rc,
			   const manual_control_setpoint_s &m, uint64_t now)
	{
		if (!raw.timestamp_last_signal || raw.timestamp_last_signal > now
		    || now - raw.timestamp_last_signal >= 200000 || raw.rc_lost || raw.rc_failsafe
		    || raw.channel_count < 4 || raw.input_source == input_rc_s::RC_INPUT_SOURCE_MAVLINK
		    || raw.input_source == input_rc_s::RC_INPUT_SOURCE_UNKNOWN) {
			receiver_since = 0;
			return false;
		}

		if (!receiver_since || raw.input_source != receiver || raw.channel_count != channels) {
			receiver = raw.input_source;
			channels = raw.channel_count;
			receiver_since = raw.timestamp_last_signal;
			return false;
		}

		return rc.channel_count == channels && rc.timestamp <= raw.timestamp_last_signal
		       && m.timestamp_sample > receiver_since && lowStick(m, rc, now);
	}

	static bool authorized(bool failsafe, uint8_t intended, uint8_t actual)
	{
		return !failsafe && intended == actual;
	}

	bool active(uint64_t arm) const { return captured_at && arm == epoch; }
	// A mode change, neutral stick, or stale demand alone must not
	// re-enable differential thrust on the ground.
	bool release(uint64_t arm, uint64_t sample, uint64_t demand)
	{
		if (!active(arm) || demand <= captured_at || demand > sample) { return false; }
		*this = {};
		return true;
	}

	// A new PX4 ground report after idle capture is independent of
	// the observer's potentially persistent airborne flag at idle.
	bool resting(uint64_t sample, const vehicle_land_detected_s &land) const
	{
		return captured_at && land.timestamp > captured_at && land.timestamp <= sample
		       && sample - land.timestamp < 1250000 && land.at_rest && land.landed && land.maybe_landed
		       && land.ground_contact && land.has_low_throttle && !land.freefall
		       && !land.vertical_movement && !land.horizontal_movement && !land.rotational_movement;
	}

	void interrupt() { last = since = 0; }

	static bool lowStick(const manual_control_setpoint_s &m, const rc_channels_s &rc, uint64_t now)
	{
		// Unchanged sticks may be republished only after 300 ms. Require
		// fresh corroboration from the decoded RC frame, not its heartbeat.
		if (!m.valid || m.data_source != manual_control_setpoint_s::SOURCE_RC || !m.timestamp_sample
		    || rc.signal_lost || rc.timestamp < m.timestamp_sample || rc.timestamp > now
		    || now - rc.timestamp >= 200000 || !(m.throttle >= -1.f && m.throttle < -.5f)
		    || !(fabsf(m.roll) < .1f && fabsf(m.pitch) < .1f && fabsf(m.yaw) < .1f)) { return false; }

		const auto agrees = [&](int axis, float stick) {
			const int n = rc.function[axis];
			return n >= 0 && n < rc.channel_count && n < int(sizeof(rc.channels) / sizeof(rc.channels[0]))
			       && fabsf(rc.channels[n] - stick) < .0001f;
		};
		return agrees(rc_channels_s::FUNCTION_THROTTLE, m.throttle) && agrees(rc_channels_s::FUNCTION_ROLL, m.roll)
		       && agrees(rc_channels_s::FUNCTION_PITCH, m.pitch) && agrees(rc_channels_s::FUNCTION_YAW, m.yaw);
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
		// A repeated, still-fresh last RC frame cannot complete the dwell.
		if (sample - since < 150000 || (rechecked ? land.timestamp : descent_sample) < since + 150000) { return false; }
		captured_at = sample;
		return true;
	}
};
}
