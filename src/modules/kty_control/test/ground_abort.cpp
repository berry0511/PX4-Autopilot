#include <lib/kty/GroundAbort.hpp>
#include <lib/kty/Timing.hpp>
#include <cassert>
#include <cstdio>

int main()
{
	for (unsigned fault = 0; fault < 54; ++fault) {
		kty::GroundAbort guard{};
		vehicle_status_s v{};
		vehicle_local_position_s l{};
		kty_flight_state_s flight{};
		actuator_motors_s m{};
		l.xy_valid = l.z_valid = l.v_z_valid = l.v_xy_valid = true;
		v.arming_state = v.ARMING_STATE_ARMED;
		v.armed_time = 1000000;
		if (fault >= 46) { v.takeoff_time = 1002000; }
		v.nav_state_timestamp = 1010000;
		v.nav_state_user_intention = v.nav_state = v.NAVIGATION_STATE_AUTO_TAKEOFF;
		constexpr uint64_t dt = kty::Timing::period_us * kty::Timing::control_divisor;
		for (unsigned i = 0; i < 120; ++i) {
			const uint64_t now = 1100000 + i * dt;
			if (i == 30) {
				v.nav_state_user_intention = v.nav_state = v.NAVIGATION_STATE_AUTO_LOITER;
				v.nav_state_timestamp = now - 1;
			}
			v.timestamp = l.timestamp = l.timestamp_sample = flight.timestamp = flight.timestamp_sample = m.timestamp = m.timestamp_sample = now;
			for (int j = 0; j < 4; ++j) { m.control[j] = i < 30 && fault != 1 ? .2f : 0.f; }
			kty_hold_transition_s proof{v.nav_state_timestamp, v.armed_time, 1010000};
			bool calm = true, armed = true;
			if (i == 4) {
				// Native landed is still true during the first positive ramp.
				if (fault == 37) { ++l.z_reset_counter; }
				if (fault == 38) { calm = false; }
				if (fault == 39) { l.v_z_valid = false; }
				if (fault == 40) { flight.airborne = true; }
				if (fault == 41) { ++l.ref_timestamp; }
				if (fault == 42) { l.x = NAN; }
				if (fault == 43) { l.y = NAN; }
				if (fault == 44) { m.timestamp_sample -= 21000; }
			}
			if (i == 5) {
				l.v_z_valid = true;
				flight.airborne = false;
				l.x = l.y = 0.f;
			}
			if (i == 29 && fault == 45) { v.nav_state_timestamp = 0; }
			if (i == 29 || i == 30) {
				switch (fault) {
				case 2: flight.airborne = true; break;
				case 3: v.takeoff_time = now; break;
				case 4: v.failsafe = true; break;
				case 5: v.nav_state_user_intention = 0; break;
				case 6: m.timestamp_sample = 0; break;
				case 7: flight.timestamp_sample = now + 1; break;
				case 8: l.timestamp_sample -= 55000; break;
				case 9: ++l.z_reset_counter; break;
				case 10: l.z = -.25f; break;
				case 11: l.vz = -.15f; break;
				case 12: l.vx = -.2f; break;
				case 13: l.vy = NAN; break;
				case 14: l.xy_valid = false; break;
				case 15: l.z_valid = false; break;
				case 16: l.v_xy_valid = false; break;
				case 17: l.v_z_valid = false; break;
				case 18: l.dist_bottom_valid = true; l.dist_bottom = .8f; break;
				case 19: armed = false; break;
				case 20: calm = false; break;
				case 21: m.control[3] = NAN; break;
				case 22: m.reversible_flags = 1; break;
				case 23: if (i == 30) { m.control[1] = .01f; } break;
				case 24: v.nav_state = v.nav_state_user_intention = v.NAVIGATION_STATE_AUTO_RTL; break;
				case 25: v.armed_time = now; break;
				case 26: v.nav_state_timestamp = 0; break;
				case 27: v.timestamp = now + 1; break;
				case 28: m.timestamp_sample -= 50000; break;
				case 29: proof = {}; break;
				case 30: --proof.armed_time; break;
				case 31: --proof.previous_timestamp; break;
				case 32: ++l.xy_reset_counter; break;
				case 33: ++l.vxy_reset_counter; break;
				case 34: ++l.vz_reset_counter; break;
				case 35: ++l.ref_timestamp; break;
				case 36: m.timestamp_sample -= 21000; break;
				}
			}
			if (fault == 53 && i == 29) { proof = {}; }
			if (fault == 53 && i >= 30) { proof.timestamp = v.nav_state_timestamp = 1100000 + 28 * dt; }
			if (fault == 52 && i == 29) { proof.timestamp = now - 1; }
			if (fault == 51 && i == 30) {
				m.control[0] = .1f;
				flight.timestamp_sample = l.timestamp_sample = now - dt;
			}
			if (fault == 48 && i == 21) { flight.airborne = true; }
			if (fault == 49 && i == 21) { v.takeoff_time = 0; }
			if (fault == 50 && i == 21) { v.takeoff_time = now; }
			const uint64_t previous = fault == 47 ? 1001000 : 1005000;
			const bool accept = guard.update(now, armed, i < 10, calm, v, l, flight, m, proof, previous);
			assert(accept == ((fault == 0 || fault == 46) && i >= 30));
		}

		if (fault >= 37 && fault < 46) {
			// A distinct accepted TAKEOFF has its own ground reference.
			l.x = l.y = 0.f;
			v.nav_state_user_intention = v.nav_state = v.NAVIGATION_STATE_AUTO_TAKEOFF;
			const uint64_t entry = v.nav_state_timestamp = 3000000;

			for (unsigned i = 1; i <= 40; ++i) {
				const uint64_t now = entry + i * dt;
				if (i == 30) {
					v.nav_state_user_intention = v.nav_state = v.NAVIGATION_STATE_AUTO_LOITER;
					v.nav_state_timestamp = now - 1;
				}

				v.timestamp = l.timestamp = l.timestamp_sample = flight.timestamp = flight.timestamp_sample = m.timestamp = m.timestamp_sample = now;
				for (int j = 0; j < 4; ++j) { m.control[j] = i < 30 ? .2f : 0.f; }
				kty_hold_transition_s proof{v.nav_state_timestamp, v.armed_time, entry};
				assert(guard.update(now, true, i < 10, true, v, l, flight, m, proof) == (i >= 30));
			}
		}
	}
	for (int fault = 0; fault <= 35; ++fault) {
		kty::HoldContact contact{};
		vehicle_status_s v{};
		vehicle_local_position_s p{};
		kty_flight_state_s f{};
		v.arming_state = v.ARMING_STATE_ARMED;
		v.armed_time = 1000000;
		v.takeoff_time = 1200000;
		p.xy_valid = p.z_valid = p.v_xy_valid = p.v_z_valid = true;
		constexpr uint64_t dt = kty::Timing::period_us * kty::Timing::control_divisor;
		constexpr uint64_t entry = 3000000;
		for (int i = -1; i < 250; ++i) {
			const uint64_t now = entry + i * dt;
			v.nav_state = v.nav_state_user_intention = i < 0 ? v.NAVIGATION_STATE_AUTO_LAND : v.NAVIGATION_STATE_AUTO_LOITER;
			v.nav_state_timestamp = i < 0 ? 2000000 : entry;
			v.timestamp = p.timestamp = p.timestamp_sample = f.timestamp = f.timestamp_sample = now;
			f.airborne = true;
			p.dist_bottom_valid = fault >= 27;
			p.dist_bottom = .02f;
			kty_hold_transition_s proof{entry, v.armed_time, 2000000};
			bool stable = true, neutral = true;
			uint64_t target = entry, thrust = now;

			if (i == 100) {
				switch (fault) {
				case 1: stable = false; break;
				case 2: neutral = false; break;
				case 3: ++v.armed_time; break;
				case 4: ++v.takeoff_time; break;
				case 5: v.failsafe = true; break;
				case 6: v.nav_state_user_intention = 0; break;
				case 7: p.vz = -.5f; break;
				case 8: ++p.z_reset_counter; break;
				case 9: ++p.ref_timestamp; break;
				case 10: p.v_xy_valid = false; break;
				case 11: p.dist_bottom_valid = true; p.dist_bottom = .6f; break;
				case 12: f.airborne = false; break;
				case 13: f.timestamp_sample = entry; break;
				case 14: thrust = now + 1; break;
				case 15: ++target; break;
				case 16: v.nav_state_timestamp++; break;
				case 17: p.vx = NAN; break;
				case 18: p.timestamp_sample = 0; break;
				case 19: p.z = NAN; break;
				case 20: p.v_z_valid = false; break;
				case 21: p.vy = 1.f; break;
				case 26: p.vz = -.1f; break;
				case 27: p.dist_bottom = .12f; break;
				case 28: p.dist_bottom_valid = false; break;
				case 29: p.vz = -.10f; break;
				case 30: p.dist_bottom += .04f; break;
				}
			}

			if (fault == 22) { --proof.previous_timestamp; }
			if (fault == 23) { --proof.timestamp; }
			if (fault == 31 && i < 10) { neutral = false; }
			const bool crossing = contact.crossing(v);
			const bool captured = fault >= 33 && i >= 0;
			f.landing_idle = captured;
			if (captured) { neutral = false; target = 0; }
			if (fault == 34 && i == 0) { p.vz = -.1f; }
			if (fault == 35 && i == 100) { p.dist_bottom = .15f; }
			if (fault == 32 && i == 0) { p.vz = -.1f; }
			if ((fault == 0 || fault == 32) && i == 0) { assert(crossing); }
			const bool ok = contact.update(now, v, p, f, proof, stable, fault != 24 && i < 0,
						       fault != 25 && i < 0, neutral, thrust, target, ((fault == 29 || fault == 30) && i >= 90)
						       || (captured && i > 0), captured);
			if (captured) {
				assert(ok == (fault == 33 || (fault == 35 && i < 100)));
				continue;
			}

			if (crossing) { assert(!ok); }
			assert(ok == (fault == 32 ? false : fault == 31 ? i >= 10 : i > 0 && (fault < 22 || fault > 25) && (!fault || i < 100)));
		}
	}
	printf("PASS %u Hz: 54 ramp cases, 9 retries, 36 contact handovers\n", unsigned(kty::Timing::control_hz));
}
