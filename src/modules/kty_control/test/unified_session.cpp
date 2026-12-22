// Host regression: log100.ulg timing, without assuming the actual missing
// per-tick acceleration endpoint or synthesizing an IMU sample.
#include "../MotorSession.hpp"
#include "../ImuGrid.hpp"
#include <cassert>
#include <cstdio>
#include <uORB/topics/vehicle_imu.h>

int main()
{
	using V = vehicle_status_s;
	using M = manual_control_setpoint_s;
	constexpr uint64_t arm = 175583766;
	V v{};
	M rc{};
	actuator_armed_s a{};
	kty::MotorSession session{};
	v.vehicle_type = V::VEHICLE_TYPE_ROTARY_WING;
	v.nav_state = V::NAVIGATION_STATE_POSCTL;
	v.arming_state = V::ARMING_STATE_DISARMED;
	v.pre_flight_checks_pass = true;
#if defined(KTY_H743_SIH) || defined(KTY_H743_HITL)
	v.hil_state = V::HIL_STATE_ON;
#endif
	v.timestamp = a.timestamp = arm - 10000;
	rc.timestamp_sample = 175566712;
	rc.valid = true;
	rc.data_source = M::SOURCE_RC;
	assert(!session.allow(arm - 1000, v, a, rc) && session.waiting());
	auto automatic = session;
	a.armed = true;
	v.arming_state = V::ARMING_STATE_ARMED;
	v.armed_time = arm;
	v.timestamp = a.timestamp = arm + 101;
	assert(!session.allow(arm + 200, v, a, rc) && session.waiting());

	vehicle_imu_s imu{};
	imu.timestamp_sample = 175714590;
	imu.delta_angle_dt = 9860;
	imu.delta_velocity_dt = 3918;
	kty::ImuGrid grid;
	const unsigned failure = grid.push(imu, imu.timestamp_sample, {}, imu.timestamp_sample + 650,
		[](const kty::ImuGrid::Bin &) { assert(false); return false; });
	assert(failure == 8 && session.keepPending(failure, false));
	assert(!session.keepPending(failure, true) && !session.keepPending(4, false));
	assert(session.waiting() && !session.epoch);
	rc.timestamp_sample = 175878713;
	auto high = session;
	rc.throttle = .6f;
	assert(!high.allow(rc.timestamp_sample + 1, v, a, rc));
	rc.throttle = 0.f;
	assert(!high.allow(rc.timestamp_sample + 2, v, a, rc));
	assert(session.allow(rc.timestamp_sample + 2, v, a, rc));
	assert(!session.waiting() && !session.keepPending(failure, false));
	session.revoke();
	assert(!session.allow(rc.timestamp_sample + 3, v, a, rc));
	v.nav_state = V::NAVIGATION_STATE_AUTO_TAKEOFF;
	assert(!session.allow(rc.timestamp_sample + 4, v, a, {}));
	assert(automatic.allow(arm + 200, v, a, {}));
	auto ground = automatic;
	v.nav_state = V::NAVIGATION_STATE_AUTO_LOITER;
	assert(!ground.allow(arm + 250, v, a, {}));
	v.takeoff_time = arm + 500;
	assert(automatic.allow(arm + 600, v, a, {}));
	v.nav_state = V::NAVIGATION_STATE_AUTO_LAND;
	v.failsafe = true;
	assert(automatic.allow(arm + 700, v, a, {}));
	a.termination = true;
	assert(!automatic.allow(arm + 800, v, a, {}));
	a.termination = false;
	assert(!automatic.allow(arm + 900, v, a, {}));
	puts("PASS pending arm timing, high stick, takeover, landed guard, failsafe LAND, termination");
}
