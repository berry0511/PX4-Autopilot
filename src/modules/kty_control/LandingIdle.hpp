#pragma once

#include <cmath>
#include <cstdint>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/rc_channels.h>
#include <uORB/topics/vehicle_land_detected.h>

namespace kty
{
// This is a restriction on KTY allocation requests, never an arming or
// landing decision. Only a later Commander arming epoch can lift it.
struct LandingIdle {
	uint64_t epoch{}, airborne_stamp{}, last{}, since{}, captured_arm{};
	uint8_t mode{};

	bool active(uint64_t arm) const { return captured_arm && arm == captured_arm; }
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

	bool update(uint64_t sample, uint64_t arm, uint64_t lift, uint8_t nav, const vehicle_land_detected_s &land,
		    bool airborne, bool descent, double throttle, double vz, double rate)
	{
		if (active(arm)) { return true; }

		if (epoch != arm) {
			epoch = arm;
			airborne_stamp = 0;
			interrupt();
		}

		const bool fresh = arm && arm < lift && lift <= land.timestamp && land.timestamp <= sample
				   && sample - land.timestamp < 1250000 && !land.freefall;

		if (fresh && airborne && !land.ground_contact && !land.maybe_landed && !land.landed) {
			airborne_stamp = land.timestamp;
		}

		if (!fresh || airborne_stamp < lift || airborne_stamp >= land.timestamp || !land.landed
		    || !land.maybe_landed || !land.ground_contact || !land.in_descend || !land.has_low_throttle
		    || land.horizontal_movement || land.vertical_movement || land.rotational_movement || !descent
		    || !(throttle >= 0. && throttle < 15. && fabs(vz) < .12 && rate >= 0. && rate < .15)) {
			interrupt();
			return false;
		}

		if (!last || sample <= last || sample - last > 30000 || nav != mode) { since = sample; }
		last = sample;
		mode = nav;
		if (sample - since < 150000) { return false; }
		captured_arm = arm;
		return true;
	}
};
}
