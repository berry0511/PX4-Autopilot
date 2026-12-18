#pragma once

#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/manual_control_setpoint.h>

namespace kty
{
// One Commander arming epoch, not an arming request. Never join live after
// a task restart or re-acquire drive following a revoke in the same epoch.
struct MotorSession {
	uint64_t epoch{};
	bool ready{};

	void revoke() { epoch = 0; ready = false; }

	bool allow(uint64_t now, const vehicle_status_s &v, const actuator_armed_s &a, const manual_control_setpoint_s &m)
	{
		if (!a.timestamp || now - a.timestamp > 750000 || !v.timestamp || now - v.timestamp > 750000
		    || v.failsafe || v.calibration_enabled || v.rc_calibration_in_progress
		    || v.hil_state != vehicle_status_s::HIL_STATE_OFF || v.is_vtol
		    || v.vehicle_type != vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
		    || v.nav_state != vehicle_status_s::NAVIGATION_STATE_STAB
		    || a.kill || a.lockdown || a.termination || a.in_esc_calibration_mode
		    || !m.valid || m.data_source != manual_control_setpoint_s::SOURCE_RC
		    || !m.timestamp_sample || now - m.timestamp_sample > 250000
		    || !(m.throttle >= -1.f && m.throttle <= 1.f)) {
			revoke();
			return false;
		}

		if (!a.armed && v.arming_state == vehicle_status_s::ARMING_STATE_DISARMED) {
			epoch = 0;
			ready = !v.armed_time && v.pre_flight_checks_pass && m.throttle < -.8f;
			return false;
		}

		// Commander publishes actuator_armed first. Wait for matching status.
		if (!a.armed || v.arming_state != vehicle_status_s::ARMING_STATE_ARMED
		    || !v.armed_time || v.armed_time > a.timestamp || v.armed_time > v.timestamp) {
			if (epoch) { revoke(); }

			return false;
		}

		if (ready && m.timestamp_sample >= v.armed_time) {
			ready = false;
			if (m.throttle < -.8f) { epoch = v.armed_time; }
		}

		if (epoch && epoch != v.armed_time) { revoke(); }

		return epoch != 0;
	}
};
}
