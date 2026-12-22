#include "../MotorSession.hpp"
#include "X500Shadow.hpp"
#include "../PilotModes.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

int main()
{
	using V = vehicle_status_s;
	using M = manual_control_setpoint_s;
	constexpr uint64_t t = 1000000;
	V v{};
#if defined(KTY_H743_SIH) || defined(KTY_H743_HITL)
	v.hil_state = V::HIL_STATE_ON;
	constexpr auto wrong_hil = V::HIL_STATE_OFF;
#else
	constexpr auto wrong_hil = V::HIL_STATE_ON;
#endif
	v.timestamp = t;
	v.vehicle_type = V::VEHICLE_TYPE_ROTARY_WING;
	v.pre_flight_checks_pass = true;
	v.nav_state = V::NAVIGATION_STATE_STAB;
	v.arming_state = V::ARMING_STATE_DISARMED;
	M m{};
	m.valid = true;
	m.data_source = M::SOURCE_RC;
	m.throttle = -1.f;
	m.timestamp_sample = t;
	actuator_armed_s a{};
	a.timestamp = t;
	kty::MotorSession session{};
	assert(!session.canWait(t, v, a, m) && !session.ready);
	assert(!session.allow(t, v, a, m) && session.ready);
	assert(session.canWait(t, v, a, m) && !session.epoch && session.ready);
	v.arming_state = V::ARMING_STATE_ARMED;
	v.armed_time = v.timestamp = a.timestamp = t + 1;
	a.armed = true;
	assert(!session.allow(t + 1, v, a, m));
	m.timestamp_sample = t + 2;
	auto high = session;
	m.throttle = .1f;
	assert(!high.allow(t + 2, v, a, m));
	m.throttle = -1.f;
	assert(!high.allow(t + 2, v, a, m));
	assert(session.allow(t + 2, v, a, m));
	m.throttle = 0.f;
	assert(session.allow(t + 500001, v, a, m));
	assert(session.canWait(t + 500001, v, a, m));
	assert(!session.canWait(t + 500002, v, a, m));

	for (int i = 0; i < 19; ++i) {
		auto s = session;
		auto status = v;
		auto arm = a;
		auto rc = m;
		switch (i) {
		case 0: arm.kill = true; break;
		case 1: arm.lockdown = true; break;
		case 2: arm.termination = true; break;
		case 3: arm.in_esc_calibration_mode = true; break;
		case 4: arm.armed = false; break;
		case 5: status.failsafe = true; break;
		case 6: status.nav_state = V::NAVIGATION_STATE_AUTO_LAND; break;
		case 7: status.nav_state = V::NAVIGATION_STATE_OFFBOARD; break;
		case 8: status.armed_time--; break;
		case 9: status.timestamp = 1; break;
		case 10: arm.timestamp = 1; break;
		case 11: rc.valid = false; break;
		case 12: rc.timestamp_sample--; break;
		case 13: rc.throttle = NAN; break;
		case 14: rc.data_source = M::SOURCE_MAVLINK_0; break;
		case 15: status.hil_state = wrong_hil; break;
		case 16: status.rc_calibration_in_progress = true; break;
		case 17: status.calibration_enabled = true; break;
		case 18: status.is_vtol = true; break;
		}

		assert(!s.canWait(t + 500001, status, arm, rc));
		assert(s.epoch == session.epoch);
		assert(!s.allow(t + 500001, status, arm, rc));
		assert(!s.allow(t + 500001, v, a, m));
	}

	for (auto mode : {V::NAVIGATION_STATE_ALTCTL, V::NAVIGATION_STATE_POSCTL}) {
		auto status = v;
		status.nav_state = mode;
		auto arm = a;
		auto rc = m;
		kty::MotorSession assisted;
		arm.armed = false;
		status.armed_time = 0;
		status.arming_state = V::ARMING_STATE_DISARMED;
		rc.throttle = .2f;
		assert(!assisted.allow(t + 3, status, arm, rc) && !assisted.ready);
		rc.throttle = 0.f;
		assert(!assisted.allow(t + 3, status, arm, rc) && assisted.ready);
		arm.armed = true;
		arm.timestamp = status.armed_time = status.timestamp = t + 4;
		status.arming_state = V::ARMING_STATE_ARMED;
		assert(!assisted.allow(t + 4, status, arm, rc));
		auto changed = assisted;
		rc.timestamp_sample = t + 5;
		rc.throttle = std::nextafter(.1f, 1.f);
		assert(!changed.allow(t + 5, status, arm, rc));
		rc.throttle = 0.f;
		assert(!changed.allow(t + 5, status, arm, rc));
		auto denied = assisted;
		status.pre_flight_checks_pass = false;
		assert(!denied.allow(t + 5, status, arm, rc));
		status.pre_flight_checks_pass = true;
		assert(!denied.allow(t + 5, status, arm, rc));
		rc.throttle = .1f;
		assert(assisted.allow(t + 5, status, arm, rc));
		status.nav_state = mode == V::NAVIGATION_STATE_ALTCTL ? V::NAVIGATION_STATE_POSCTL : V::NAVIGATION_STATE_ALTCTL;
		assert(assisted.allow(t + 6, status, arm, rc));
		arm.kill = true;
		assert(!assisted.allow(t + 7, status, arm, rc));
		arm.kill = false;
		assert(!assisted.allow(t + 8, status, arm, rc));
	}
	for (auto mode : {V::NAVIGATION_STATE_ALTCTL, V::NAVIGATION_STATE_POSCTL}) {
		auto status = v;
		status.nav_state = mode;
		auto arm = a;
		auto rc = m;
		rc.throttle = .1f;
		status.arming_state = V::ARMING_STATE_DISARMED;
		arm.armed = false;
		status.armed_time = 0;
		status.pre_flight_checks_pass = false;
		kty::MotorSession edge;
		assert(!edge.allow(t + 3, status, arm, rc));
		arm.armed = true;
		arm.timestamp = t + 4;
		auto split = edge;
		auto high_rc = rc;
		high_rc.throttle = .4f;
		high_rc.timestamp_sample = t + 4;
		assert(!split.canWait(t + 4, status, arm, high_rc));
		assert(edge.canWait(t + 4, status, arm, rc));
		assert(!split.allow(t + 4, status, arm, high_rc));
		assert(!edge.allow(t + 4, status, arm, rc));
		status.arming_state = V::ARMING_STATE_ARMED;
		status.armed_time = status.timestamp = t + 4;
		status.pre_flight_checks_pass = true;
		assert(!edge.allow(t + 4, status, arm, rc));
		rc.timestamp_sample = t + 5;
		assert(edge.canWait(t + 5, status, arm, rc));
		assert(!edge.epoch && edge.ready);
		assert(edge.allow(t + 5, status, arm, rc));
		assert(!split.allow(t + 5, status, arm, rc));
		kty::MotorSession joined;
		assert(!joined.allow(t + 5, status, arm, rc));
	}
	puts("PASS assisted neutral, stale stick, high stick, mode transition and kill");

	for (int axis = 0; axis < 3; ++axis) {
		matrix::Vector3d request{};
		request(axis) = axis == 2 ? -1. : 1.;
		kty::QuadAllocation q{};
		assert(kty::QuadAllocation::solve(50., 40., request, q, kty::QuadAllocation::Spin::X500));
		actuator_motors_s frame{};
		assert(kty::x500Shadow(q, t, t + 2500, frame));
		const auto &u = frame.control;
		// Positive roll: left up. Positive stick pitch: rear up. Positive
		// clockwise yaw: increase CCW pair. Logical FR,RL,FL,RR.
		if (axis == 0) { assert(u[1] > u[0] && u[2] > u[3]); }
		if (axis == 1) { assert(u[1] > u[2] && u[3] > u[0]); }
		if (axis == 2) { assert(u[0] > u[2] && u[1] > u[3]); }
		for (unsigned i = 4; i < frame.NUM_CONTROLS; ++i) { assert(std::isnan(u[i])); }

		assert(!kty::x500Shadow(q, t, t + 2501, frame));
		q.rotor[3] = NAN;
		assert(!kty::x500Shadow(q, t, t, frame));
	}
	kty::PilotModes modes;
	kty::QuadRateLoop::Sample in{};
	in.idle = true;
	in.cosine = cos(.35);
	in.tilt = matrix::Quatd{matrix::Euler<double>{.35, 0., 0.}};

	for (unsigned i = 0; i < kty::Timing::observer_hz; ++i) {
		in.time_us = t + kty::Timing::period_us * i;
		kty::QuadRateLoop::Trace trace{};
		assert(modes.step(kty::PilotModes::Mode::Stabilized, {1., -1., 1., -.81}, {}, in, 0., trace, true));

		if (i) {
			assert(trace.allocation_time == in.time_us - ((i + 1) % kty::Timing::control_divisor) * kty::Timing::period_us);
			for (auto r : trace.allocation.rotor) { assert(r == 10.); }

			assert(trace.allocation.realized.norm() == 0. && trace.allocation.collective == 0.);
		}
	}
	modes.clear();
	in = {};
	in.cosine = 1.;
	for (unsigned i = 0; i < 600; ++i) {
		in.time_us = t + kty::Timing::period_us * i;
		in.up_acceleration = i < 500 ? 220. : 0.;
		in.idle = i >= 500;
		kty::QuadRateLoop::Trace trace{};
		assert(modes.step(kty::PilotModes::Mode::Stabilized, {0., 0., 0., in.idle ? -1. : 0.}, {}, in, 0., trace, true));
		if (in.idle) { assert(trace.flight.airborne && trace.flight.pre_rp && trace.flight.pre_yaw); }
	}

	puts("PASS low stick preserves airborne feedback for 100 simulated ticks");
	puts("PASS allocations: full stick plus 0.35 rad tilt at idle");
	puts("PASS post-arm low RC, 19 revocations, no automatic restart, Quad X signs and freshness");
}
