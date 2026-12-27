#include "../MagneticInputs.hpp"
#include <cassert>
#include <cstdio>

int main()
{
	using Start = kty::MagneticInputs::Startup;
	using Frames = kty::HeadingFrames;
	assert(Frames::seedStrength(.3) && Frames::seedStrength(.9));
	assert(!Frames::seedStrength(.299999) && !Frames::seedStrength(.900001));
	assert(!Frames::seedStrength(NAN) && !Frames::seedStrength(INFINITY));

	Start gate;
	kty::MagneticInputs fields;
	auto &slot = fields.slots[0];
	auto &m = slot.sample;
	vehicle_status_s status{};
	status.arming_state = vehicle_status_s::ARMING_STATE_DISARMED;
	uint64_t now = 2000000;
	auto check = [&]() { return gate.check(fields.slots, {}, {}, now, status, true); };
	auto step = [&](float x, float y = 0.f) {
		now += 20000;
		m.timestamp_sample = status.timestamp = now;
		m.device_id = 123;
		m.magnetometer_ga[0] = x;
		m.magnetometer_ga[1] = y;
		// Identity sample attitude: the two inputs start in the same frame.
		slot.measured = matrix::Vector3d{x, y, 0.};
		slot.tracker.value = slot.measured;
		return check();
	};
	assert(check() == Start::NoField);
	gate = {};
	assert(step(.35f) == Start::Ready);
	assert(step(.27f) == Start::Strength);
	assert(step(.95f) == Start::Strength);
	// Less than ten degrees apart in 3D, but perpendicular headings.
	m.magnetometer_ga[0] = .03f;
	m.magnetometer_ga[2] = .4f;
	slot.measured = matrix::Vector3d{.03, 0., .4};
	slot.tracker.value = matrix::Vector3d{0., .03, .4};
	assert(check() == Start::Changed);
	slot.tracker.value = matrix::Vector3d{.03, 0., .4};
	assert(check() == Start::Settling);
	m.magnetometer_ga[0] = 0.f;
	m.magnetometer_ga[1] = .03f;
	slot.measured = matrix::Vector3d{0., .03, .4};
	slot.tracker.value = matrix::Vector3d{0., .03, .4};
	assert(check() == Start::Changed);
	m.magnetometer_ga[2] = 0.f;
	assert(step(.35f) == Start::Settling);

	for (int i = 0; i < 800; ++i) {
		assert(check() == Start::Settling);
	}

	assert(step(0.f, .35f) == Start::Changed);
	assert(step(.35f) == Start::Settling);
	m.device_id++;
	assert(check() == Start::Changed);
	assert(step(.35f) == Start::Settling);
	m.calibration_count++;
	assert(check() == Start::Changed);
	assert(step(.35f) == Start::Settling);
	m.timestamp_sample--;
	assert(check() == Start::Changed);
	m.timestamp_sample = now + 1;
	assert(check() == Start::NoField);
	m.timestamp_sample = now - 250001;
	assert(check() == Start::NoField);
	m.timestamp_sample = now;
	status.timestamp = 0;
	assert(check() == Start::Authority);
	status.timestamp = now - 1000001;
	assert(check() == Start::Authority);
	status.timestamp = now + 1;
	assert(check() == Start::Authority);
	status.timestamp = now;
	slot.tracker.value(0) = .27;
	assert(check() == Start::Strength);
	assert(step(.35f) == Start::Settling);
	assert(step(.27f) == Start::Strength);

	for (int i = 0; i < 50; ++i) {
		assert(step(.35f) == Start::Settling);
	}

	assert(step(.35f) == Start::Ready);
	assert(step(.28f) == Start::Strength);
	assert(step(.35f) == Start::Settling);
	assert(gate.check(fields.slots, {}, {}, now, status, false) == Start::Tilt);
	status.arming_state = vehicle_status_s::ARMING_STATE_ARMED;
	assert(step(.35f) == Start::Authority);
	status.arming_state = vehicle_status_s::ARMING_STATE_DISARMED;
	assert(step(.35f) == Start::Authority);
	gate = {};
	status.latest_disarming_reason = 1;
	assert(step(.35f) == Start::Authority);
	// Prior arming history alone cannot authorize a cold scan. Re-entry needs
	// independent, current land and output authorization evidence.
	actuator_armed_s arm{};
	vehicle_land_detected_s land{};
	arm.timestamp = land.timestamp = now;
	land.landed = land.at_rest = true;
	arm.force_motor_stop = true;
	assert(Start::grounded(now, status, arm, land));
	arm.armed = true;
	assert(!Start::grounded(now, status, arm, land));
	arm.armed = false;
	land.freefall = true;
	assert(!Start::grounded(now, status, arm, land));
	land.freefall = false;
	land.at_rest = false;
	assert(!Start::grounded(now, status, arm, land));
	land.at_rest = true;
	land.timestamp = now - 1250001;
	assert(!Start::grounded(now, status, arm, land));
	land.timestamp = now;
	arm.timestamp = now + 1;
	assert(!Start::grounded(now, status, arm, land));
	arm.timestamp = now;
	m.timestamp_sample = 0;
	auto restart = [&]() {
		return gate.check(fields.slots, {}, {}, now, status, true, Start::grounded(now, status, arm, land));
	};
	assert(restart() == Start::NoField);
	for (int i = 0; i <= 50; ++i) {
		now += 20000;
		arm.timestamp = land.timestamp = status.timestamp = m.timestamp_sample = now;
		assert(restart() == (i == 50 ? Start::Ready : Start::Settling));
	}
	assert(arm.force_motor_stop && gate.armed_once && check() == Start::Authority);
	// The first magnetometer is weak. Only verified ground may select an
	// alternate, and recovery of the first cannot shorten the dwell.
	gate = {};
	status.latest_disarming_reason = 0;
	auto &second = fields.slots[1];
	second = slot;
	second.sample.device_id = 456;
	second.tracker.value = second.measured = matrix::Vector3d{0., .43, 0.};
	assert(step(.21f) == Start::Strength);
	arm.timestamp = land.timestamp = second.sample.timestamp_sample = now;
	assert(restart() == Start::Settling && gate.index == 1);
	for (int i = 1; i <= 50; ++i) {
		now += 20000;
		arm.timestamp = land.timestamp = status.timestamp = m.timestamp_sample = second.sample.timestamp_sample = now;
		slot.tracker.value = slot.measured = matrix::Vector3d{.45, 0., 0.};
		assert(restart() == (i == 50 ? Start::Ready : Start::Settling));
		assert(gate.index == 1 && gate.device == 456);
	}
	assert(check() == Start::Authority);
	gate = {};
	slot.stale = true;
	second.stale = true;
	assert(restart() == Start::NoField);
	second.stale = false;
	assert(restart() == Start::Settling && gate.index == 1);
	slot.stale = false;
	second.stale = true;
	now += 20000;
	arm.timestamp = land.timestamp = status.timestamp = m.timestamp_sample = now;
	assert(restart() == Start::Settling && gate.index == 0 && gate.first == now);
	// After the initial scan, a bad seed invalidates the provisional
	// solution instead of approving a different device behind its back.
	slot.stale = true;
	second.stale = false;
	assert(gate.check(fields.slots, {}, {}, now, status, true, true, true) == Start::NoField);

	puts("PASS seed boundaries, absent, stale, future, duplicate, reversal, field, dwell, identity, direction, tilt and arming");
}
