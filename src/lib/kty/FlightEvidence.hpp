#pragma once

#include <cmath>
#include <cstdint>
#include <uORB/topics/kty_flight_state.h>
#include <uORB/topics/vehicle_local_position.h>

namespace kty
{
// Existing flight-state evidence window. Use the source observation, not
// the age of a republished message. This never extends a motor command.
inline bool currentControlState(uint64_t sample, uint64_t published, uint64_t edge, uint64_t now)
{
	return sample > edge && sample <= published && published <= now && now - sample <= 50000;
}

// Reporting and accounting only. Absence of a lift report never grants disarm.
inline bool confirmedLift(uint64_t now, uint64_t arm, uint64_t last_land, uint64_t takeoff,
			  const kty_flight_state_s &s)
{
	return arm && takeoff <= last_land && s.airborne && s.lift_confirmed && !s.landing_idle
	       && s.lift_time > arm && s.lift_time > last_land && s.lift_time <= s.timestamp_sample
	       && currentControlState(s.timestamp_sample, s.timestamp, arm, now);
}

// Consume each MAX lift stamp once, including when several flights
// share one arm epoch. Only LandDetector persists the total, on disarm.
struct FlightClock {
	enum class Event { None, Lift, Land };
	Event event{Event::None};
	uint64_t start{}, closed{}, pending{}, epoch{};
	bool was_landed{true};

	uint64_t observe(uint64_t now, uint64_t arm, bool landed, const kty_flight_state_s &s)
	{
		const bool lift = confirmedLift(now, arm, closed, start, s);
		return update(now, arm, landed, lift ? s.lift_time : 0);
	}

	uint64_t update(uint64_t now, uint64_t arm, bool landed, uint64_t takeoff)
	{
		event = Event::None;

		if (start && (landed || arm != epoch)) {
			if (arm == epoch && landed) { event = Event::Land; }
			if (now > start) { pending += now - start; }
			start = 0;
		}

		epoch = arm;

		// Only a touchdown edge retires the preceding interval. Moving
		// this boundary on every ground sample would discard MAX lifts
		// that lead the native release by one or more detector cycles.
		if (!arm || (landed && !was_landed)) { closed = now; }

		was_landed = landed;

		if (arm && !landed && !start && takeoff > arm && takeoff > closed && takeoff <= now) {
			start = takeoff;
			event = Event::Lift;
		}

		if (arm) { return 0; }

		const uint64_t elapsed = pending;
		pending = 0;
		return elapsed;
	}
};

inline bool liveThrust(uint64_t now, uint64_t arm, uint64_t sample, uint64_t published, float thrust_z)
{
	return arm && sample > arm && sample <= published && published <= now && now - sample < 100000
	       && thrust_z >= -1.f && thrust_z <= 0.f;
}

// No VZ: contradictory observations can veto the 8 s fallback, never
// accelerate it. Unknown horizontal speed is not evidence of no motion.
inline bool descentConsistent(const vehicle_local_position_s &p, float max_z, bool moving_xy)
{
	return !p.v_z_valid && !moving_xy && (!p.z_valid || fabsf(p.z_deriv) < max_z)
	       && (!p.dist_bottom_valid || (p.dist_bottom >= 0.f && p.dist_bottom < 1.f))
	       && (!p.v_xy_valid || (std::isfinite(p.vx) && std::isfinite(p.vy)));
}
}
