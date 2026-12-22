#pragma once

#include "PilotModes.hpp"
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/manual_control_setpoint.h>

namespace kty
{
// One Commander arming epoch, not an arming request. Never join live after
// a task restart or re-acquire drive following a revoke in the same epoch.
struct MotorSession {
	uint64_t epoch{};
	uint64_t manual_timeout_us{500000}; // refreshed from COM_RC_LOSS_T
	bool ready{};

	uint8_t ready_mode{};
	bool ground_seen{};

	void observeGround(const vehicle_status_s &v, const actuator_armed_s &a)
	{
		if (!a.armed && !v.armed_time && v.arming_state == vehicle_status_s::ARMING_STATE_DISARMED) {
			ground_seen = true;
		}
	}

	void revoke() { epoch = 0; ready = false; ground_seen = false; }

	// A rejected IMU interval is never consumed. Before the first drive,
	// preserve only a pending neutral edge, never an active permission.
	bool waiting() const { return ready && !epoch; }
	bool keepPending(unsigned code, bool gap) const { return code == 8 && !gap && waiting(); }

	static bool automatic(uint8_t mode)
	{
		return mode == vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF
		       || mode == vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER
		       || mode == vehicle_status_s::NAVIGATION_STATE_AUTO_LAND;
	}

	static bool safe(const vehicle_status_s &v, const manual_control_setpoint_s &m)
	{
		return PilotModes::idleStick(v.nav_state == vehicle_status_s::NAVIGATION_STATE_STAB, m.throttle);
	}

	// No new control tuple. A valid arm edge may be pending, but do not
	// consume it, grant authority or prime an unready session here.
	bool canWait(uint64_t now, const vehicle_status_s &v, const actuator_armed_s &a,
		     const manual_control_setpoint_s &m) const
	{
		if (!epoch && !ready) { return false; }

		auto check = *this;
		const bool allowed = check.allow(now, v, a, m);

		if (epoch) { return allowed && check.epoch == epoch; }

		return check.ready || allowed;
	}

	bool allow(uint64_t now, const vehicle_status_s &v, const actuator_armed_s &a, const manual_control_setpoint_s &m)
	{
		const bool manual = v.nav_state == vehicle_status_s::NAVIGATION_STATE_STAB;
		const bool assisted = v.nav_state == vehicle_status_s::NAVIGATION_STATE_ALTCTL
				      || v.nav_state == vehicle_status_s::NAVIGATION_STATE_POSCTL;
		const bool autonomous = automatic(v.nav_state);
		const bool takeoff = v.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF;
		const bool neutral = autonomous || safe(v, m);
#if defined(KTY_H743_SIH) || defined(KTY_H743_HITL)
		constexpr auto expected_hil = vehicle_status_s::HIL_STATE_ON;
#else
		constexpr auto expected_hil = vehicle_status_s::HIL_STATE_OFF;
#endif

		if (!a.timestamp || now - a.timestamp > 750000 || !v.timestamp || now - v.timestamp > 750000
		    || (v.failsafe && !(epoch && v.takeoff_time && autonomous && !takeoff))
		    || (a.armed && autonomous && !takeoff && !v.takeoff_time)
		    || v.calibration_enabled || v.rc_calibration_in_progress
		    || v.hil_state != expected_hil || v.is_vtol
		    || v.vehicle_type != vehicle_status_s::VEHICLE_TYPE_ROTARY_WING
		    || (!manual && !assisted && !autonomous)
		    || a.kill || a.lockdown || a.termination || a.in_esc_calibration_mode
		    || (!autonomous && (!m.valid || m.data_source != manual_control_setpoint_s::SOURCE_RC
		    || !m.timestamp_sample || now - m.timestamp_sample >= manual_timeout_us
		    || !(m.throttle >= -1.f && m.throttle <= 1.f)))) {
			revoke();
			return false;
		}

		if (!a.armed && v.arming_state == vehicle_status_s::ARMING_STATE_DISARMED) {
			epoch = 0;
			ready_mode = v.nav_state;
			ready = !v.armed_time && neutral;
			ground_seen = !v.armed_time;
			return false;
		}

		// An explicit takeoff may change the mode in the arming transaction.
		// HOLD and LAND can only continue an existing flight.
		if (!epoch && autonomous) {
			if (!takeoff || !ground_seen) {
				revoke();
				return false;
			}

			ready = true;
			ready_mode = v.nav_state;
		}

		// Commander publishes actuator_armed first. A high stick or a
		// mode change during that split must also invalidate this start.
		if (ready && (!neutral || ready_mode != v.nav_state)) {
			revoke();
			return false;
		}

		if (ready && a.armed && v.arming_state == vehicle_status_s::ARMING_STATE_DISARMED
		    && !v.armed_time && a.timestamp >= v.timestamp) {
			return false;
		}

		// Commander owns the arming decision. pre_flight_checks_pass is
		// only a health snapshot, not a receipt for the arm request. Check
		// the latest snapshot at entry, not also the previous disarmed one.
		if (!a.armed || v.arming_state != vehicle_status_s::ARMING_STATE_ARMED
		    || !v.armed_time || v.armed_time > a.timestamp || v.armed_time > v.timestamp
		    || (ready && !v.pre_flight_checks_pass)) {
			revoke();
			return false;
		}

		if (ready && (takeoff || m.timestamp_sample >= v.armed_time)) {
			ready = false;
			epoch = v.armed_time;
			ground_seen = false;
		}

		if (epoch && epoch != v.armed_time) { revoke(); }

		return epoch != 0;
	}
};
}
