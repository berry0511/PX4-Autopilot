#include "../LandingIdle.hpp"
#include "../PilotModes.hpp"
#include <cassert>
#include <cstdio>

int main()
{
	using namespace kty;
	constexpr uint64_t step = Timing::period_us * Timing::control_divisor;
	constexpr uint64_t arm = 1000000, lift = 2000000, touchdown = 3000000;
	for (int fault = 0; fault <= 18; ++fault) {
		LandingIdle idle{};
		vehicle_land_detected_s d{};
		d.timestamp = lift + 20000;
		d.vertical_movement = true; // no velocity: unknown, not a zero observation
		const uint64_t entry = lift + 10000;
		assert(!idle.blindTouchdown(d.timestamp, arm, lift, entry, d, fault != 1, 50., .1));
		d.timestamp = touchdown;
		d.has_low_throttle = d.at_rest = d.maybe_landed = true;
		assert(!idle.blindTouchdown(touchdown, arm, lift, entry, d, true, 5., .1));
		d.landed = true;
		switch (fault) {
		case 2: d.maybe_landed = false; break;
		case 3: d.at_rest = false; break;
		case 4: d.freefall = true; break;
		case 5: d.has_low_throttle = false; break;
		case 6: d.timestamp++; break;
		case 7: d.rotational_movement = true; break;
		case 8: d.horizontal_movement = true; break;
		case 9: d.timestamp = lift + 20000; break;
		}
		const bool ok = idle.blindTouchdown(fault == 10 ? touchdown + 1250000 : touchdown,
						    fault == 11 ? lift : arm, fault == 12 ? 0 : lift,
						    fault == 13 ? touchdown - 1 : entry, d, true,
						    fault == 14 ? NAN : (fault == 15 ? 15. : 5.),
						    fault == 16 ? NAN : (fault == 17 ? .15 : (fault == 18 ? -.01 : .1)));
		assert(ok == !fault && idle.active(arm) == !fault && !idle.active(arm + 1));
	}

	// The native 8 s minimum-thrust window can have started before
	// DESCEND. The first new report may already be provisional contact.
	for (unsigned fault = 0; fault <= 6; ++fault) {
		LandingIdle phase{};
		const uint64_t entry = lift + 10000;
		phase.blind_entry = fault == 1 ? entry - 1 : entry;
		vehicle_land_detected_s d{};
		d.timestamp = fault == 2 ? entry - 1 : entry + 100000;
		d.maybe_landed = d.has_low_throttle = true;
		d.freefall = fault == 3;
		d.at_rest = fault == 4;
		d.landed = fault == 5;
		d.ground_contact = fault == 6;
		assert(!phase.blindTouchdown(entry + 150000, arm, lift, entry, d, true, 5., .01));
		d.timestamp = touchdown;
		d.landed = d.at_rest = true;
		d.freefall = d.ground_contact = false;
		assert(phase.blindTouchdown(touchdown, arm, lift, entry, d, true, 5., .01) == !fault);
	}

	// A report at or just before the mode boundary requires an
	// intervening live publication and a strictly later confirmation.
	for (int fault = 0; fault <= 14; ++fault) {
		LandingIdle phase{};
		const uint64_t entry = lift + 300000, first = entry + step;
		vehicle_land_detected_s d{};
		d.timestamp = fault == 1 ? entry : entry - 1000;
		d.maybe_landed = true;
		switch (fault) {
		case 2: d.freefall = true; break;
		case 3: d.at_rest = true; break;
		case 4: d.ground_contact = true; break;
		case 5: d.landed = true; break;
		case 6: d.timestamp = lift; break;
		case 7: d.maybe_landed = false; break;
		case 14: d.timestamp = arm + step + 1; break;
		}
		assert(!phase.blindTouchdown(first, arm, lift, entry, d, true, 5., .01));
		if (fault != 8) { phase.commitBlind(fault == 9 ? entry : first, arm, fault == 14 ? arm + step : lift, entry, d); }
		assert(!phase.blindTouchdown(first + step, arm, lift, entry, d, true, 5., .01));
		d = {};
		d.landed = d.maybe_landed = d.has_low_throttle = d.at_rest = true;
		d.timestamp = fault == 10 ? first : touchdown;
		if (fault == 11) { d.timestamp = first + 1250000; }
		const uint64_t activation = fault == 12 ? entry + 1 : entry;
		if (fault == 13) { d.landed = false; }
		assert(phase.blindTouchdown(d.timestamp, arm, lift, activation, d, true, 5., .01) == (fault < 2));
	}

	for (unsigned fault = 0; fault <= 8; ++fault) {
		LandingIdle idle{};
		vehicle_land_detected_s d{};
		const uint64_t entry = lift + 200000;
		d.timestamp = fault == 1 ? entry : entry + step;
		assert(!idle.update(d.timestamp, arm, lift, 4, d, true, 0, 10., 0., .1, entry));
		d.timestamp = touchdown;
		d.landed = d.maybe_landed = d.ground_contact = d.has_low_throttle = d.at_rest = true;
		if (fault == 2) { d.at_rest = false; }
		if (fault == 3) { d.landed = false; }
		if (fault == 4) { d.ground_contact = false; }
		if (fault == 5) { d.in_descend = true; }

		for (uint64_t dt = 0; dt <= 200000; dt += step) {
			if (fault != 8) { d.timestamp = touchdown + dt; }
			assert(idle.update(touchdown + dt, arm, lift, 4, d, fault != 6, 0, 10., 0., .1,
					   fault == 7 ? 0 : entry) == (!fault && dt >= 150000));
		}
	}

	manual_control_setpoint_s m{};
	rc_channels_s rc{};
	m.data_source = m.SOURCE_RC;
	m.valid = true;
	m.timestamp_sample = lift;
	m.throttle = -.7f;
	rc.channel_count = 4;
	for (unsigned i = 0; i < 4; ++i) { rc.function[i] = i; }
	rc.channels[0] = m.throttle;
	rc.timestamp = touchdown;
	assert(LandingIdle::lowStick(m, rc, touchdown));
	assert(!LandingIdle::lowStick(m, rc, touchdown + 200000));
	assert(!LandingIdle::lowStick(m, rc, touchdown - 1));

	for (int i = 0; i < 4; ++i) {
		auto other = rc;
		other.channels[i] += .01f;
		assert(!LandingIdle::lowStick(m, other, touchdown));
		other = rc;
		other.function[i] = -1;
		assert(!LandingIdle::lowStick(m, other, touchdown));
	}

	rc.signal_lost = true;
	assert(!LandingIdle::lowStick(m, rc, touchdown));
	rc.signal_lost = false;
	LandingIdle change{};
	input_rc_s raw{};
	raw.input_source = input_rc_s::RC_INPUT_SOURCE_MAVLINK;
	raw.channel_count = 4;
	raw.timestamp_last_signal = touchdown;
	assert(!change.receiverReady(raw, rc, m, touchdown));
	assert(!change.receiverReady(raw, rc, m, touchdown));
	m.timestamp_sample = raw.timestamp_last_signal = rc.timestamp = touchdown + step;
	assert(!change.receiverReady(raw, rc, m, rc.timestamp));
	raw.input_source = input_rc_s::RC_INPUT_SOURCE_PX4FMU_SBUS;
	assert(!change.receiverReady(raw, rc, m, rc.timestamp));
	m.timestamp_sample = raw.timestamp_last_signal = rc.timestamp = touchdown + 2 * step;
	assert(change.receiverReady(raw, rc, m, rc.timestamp));
	raw.input_source = input_rc_s::RC_INPUT_SOURCE_PX4FMU_CRSF;
	assert(!change.receiverReady(raw, rc, m, rc.timestamp));
	assert(!change.receiverReady(raw, rc, m, rc.timestamp));
	m.timestamp_sample = raw.timestamp_last_signal = rc.timestamp = touchdown + 3 * step;
	assert(change.receiverReady(raw, rc, m, rc.timestamp));
	raw.rc_failsafe = true;
	assert(!change.receiverReady(raw, rc, m, rc.timestamp));
	assert(!LandingIdle::authorized(true, 18, 18));
	assert(!LandingIdle::authorized(false, 2, 18));
	assert(LandingIdle::authorized(false, 18, 18));
	m.data_source = m.SOURCE_MAVLINK_0;
	assert(!LandingIdle::lowStick(m, rc, rc.timestamp));

	for (unsigned fault = 0; fault <= 24; ++fault) {
		LandingIdle hold{};
		vehicle_land_detected_s d{};
		d.timestamp = lift + 10000;
		assert(!hold.update(d.timestamp, arm, lift, 2, d, fault != 1, false, 50., 1., .1));
		d.timestamp = touchdown;
		d.landed = d.maybe_landed = d.ground_contact = d.has_low_throttle = d.in_descend = true;
		bool active = false;
		for (uint64_t dt = 0; dt <= 200000; dt += step) {
			auto l = d;
			switch (fault) {
			case 2: l.landed = false; break;
			case 3: l.maybe_landed = false; break;
			case 4: l.ground_contact = false; break;
			case 5: l.freefall = true; break;
			case 6: l.horizontal_movement = true; break;
			case 7: l.vertical_movement = true; break;
			case 8: l.rotational_movement = true; break;
			case 9: l.has_low_throttle = false; break;
			case 10: l.in_descend = false; break;
			case 11: l.timestamp = arm - 1; break;
			case 12: l.timestamp = touchdown + 500000; break;
			case 13: if (dt >= 100000 && dt < 120000) { l.landed = false; } break;
			case 14: if (dt >= 100000 && dt < 120000) { hold.interrupt(); } break;
			case 15: if (dt >= 100000 && dt < 140000) { continue; } break;
			default: break;
			}
			active = hold.update(touchdown + dt, fault == 16 ? lift : arm, fault == 17 ? 0 : lift,
					     fault == 18 && dt >= 100000 ? 1 : 2, l, false, fault == 24 ? touchdown : (fault != 19 ? touchdown + dt : 0),
					     fault == 20 ? 15. : 10., fault == 21 ? .12 : fault == 22 ? NAN : 0.,
					     fault == 23 ? .15 : .05);
			assert(active == (!fault && dt >= 150000));
		}
		if (!fault) {
			hold.interrupt();
			assert(hold.update(4000000, arm, 0, 0, {}, false, false, 90., 2., 3.));
			auto rest = d;
			rest.at_rest = true;
			assert(!hold.resting(4000000, rest));
			rest.timestamp = 3800000;
			assert(hold.resting(4000000, rest));
			assert(!hold.resting(3799999, rest) && !hold.resting(5050000, rest));
			rest.at_rest = false;
			assert(!hold.resting(4000000, rest));
			rest.at_rest = rest.freefall = true;
			assert(!hold.resting(4000000, rest));
			rest.freefall = false;
			rest.vertical_movement = true;
			assert(!hold.resting(4000000, rest));
			auto retry = hold;
			assert(!retry.release(arm, 4000000, 0));
			assert(!retry.release(arm, 4000000, touchdown));
			assert(!retry.release(arm, 4000000, retry.captured_at));
			assert(!retry.release(arm, 4000000, 4000001));
			assert(!retry.release(arm + 1, 4000000, 3900000));
			assert(retry.active(arm));
			assert(retry.release(arm, 4000000, 3900000));
			assert(!retry.active(arm) && !retry.airborne_stamp);
			assert(!retry.update(4100000, arm, lift, 2, d, false, 4100000, 0., 0., 0.));
			assert(!hold.active(0) && !hold.update(5000000, 4500000, 0, 2, d, false, false, 45., 0., 0.));
		}
	}
	PilotModes modes;
	QuadRateLoop::Trace trace{};
	trace.request = {1., 2., 3.};
	trace.throttle = 91.;
	trace.flight.airborne = true;
	modes.resolveLandingIdle(trace);
	assert(trace.request.norm() == 0. && trace.throttle == 0. && trace.flight.airborne);
	printf("PASS %u Hz: entry, 24 counterexamples, RC freshness/mapping, epoch and resolved output\n", Timing::observer_hz);
}
