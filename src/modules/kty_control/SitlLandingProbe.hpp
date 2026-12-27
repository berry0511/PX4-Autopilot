#pragma once

#if !defined(KTY_SITL_RECEIPTS) || !defined(CONFIG_ARCH_BOARD_PX4_SITL)
#error Landing probe is for diagnostic SITL only
#endif

#include <lib/kty/FlightEvidence.hpp>
#include <lib/kty/Timing.hpp>
#include <uORB/topics/kty_landing_probe.h>
#include <uORB/topics/vehicle_status.h>
#include "QuadRateLoop.hpp"

namespace kty
{
// Passive only. L1 never uses platform landed flags. L2 records the existing lift report; neither has authority.
class SitlLandingProbe
{
	static constexpr unsigned count = Timing::observer_hz;
	static_assert(count == 250 && Timing::control_divisor == 1, "SITL cadence");
	static constexpr uint64_t period = Timing::period_us;
	double _z[count]{}, _v[count]{}, _integral{}, _drive{}, _reference{};
	unsigned _pos{}, _n{};
	uint64_t _stable{}, _since{}, _ref_time{}, _arm{}, _last{}, _first{};
	uint8_t _guidance{}, _mode{}, _z_reset{}, _v_reset{}, _q_reset{};
	bool _seeded{}, _seen_disarmed{}, _disputed{};
	kty_landing_probe_s _d{};
	kty_flight_state_s _flight{};
	uint64_t _highest{};

	void clearSupport()
	{
		_stable = _since = _ref_time = 0;
		_reference = _drive = 0.;
		_seeded = false;
	}

	bool support(double u, double hover, double tau)
	{
		auto &d = _d;
		if (!d.airborne || !d.vertical || !d.valid_feedback || d.reset || !(d.tilt_cos > .9f && d.tilt_cos <= 1.f)
		    || !(d.rate >= 0.f && d.rate < .15f) || !std::isfinite(d.accel_cm) || !std::isfinite(d.up_cm)
		    || !std::isfinite(d.speed_cm) || !(u >= 0. && u <= 100.) || !std::isfinite(tau) || tau < 1. / count) {
			clearSupport();
			return false;
		}

		_drive = _seeded ? _drive + (u - _drive) / (count * tau) : u;
		_seeded = true;
		const bool quiet = fabsf(d.accel_cm) < 35.f && fabsf(d.speed_cm) < 12.f;
		const uint64_t t = d.timestamp_sample;

		if (_guidance != d.guidance || _mode != d.mode) {
			_guidance = d.guidance;
			_mode = d.mode;
			_stable = _since = 0;
		}

		if (!d.descent) {
			_since = 0;
			if (!quiet || !(hover > 10. && hover < 95.) || fabs(_drive * double(d.tilt_cos) / hover - 1.) > .1) {
				_stable = 0;
				return false;
			}
			if (!_stable) { _stable = t; }
			if (t - _stable >= 1000000) {
				_reference = hover;
				_ref_time = t;
			}
			return false;
		}

		_stable = 0;
		if (_ref_time && t - _ref_time <= 30000000) {
			d.support = float(1. + double(d.accel_cm) / 980.665 - fmax(_drive, u) * double(d.tilt_cos) / _reference);
		}
		if (!quiet || !(u < 15. && d.support > .65f)) {
			_since = 0;
			return false;
		}
		if (!_since) {
			_since = t;
			_pos = _n = 0;
			_integral = 0.;
		}
		if (_n == count) { _integral -= _v[_pos]; } else { ++_n; }
		const double old = _z[_pos];
		_v[_pos] = double(d.speed_cm);
		_z[_pos] = double(d.up_cm);
		_integral += _v[_pos];
		_pos = (_pos + 1) % count;
		return t - _since >= 1000000 && fabs(_integral / count) < 1. && fabs(double(d.up_cm) - old) < 1.;
	}

public:
	void epoch(uint64_t arm, uint8_t state)
	{
		const bool disarmed = state == vehicle_status_s::ARMING_STATE_DISARMED && !arm;
		if (!disarmed && (!arm || state != vehicle_status_s::ARMING_STATE_ARMED)) {
			_disputed = true;
			_seen_disarmed = false;
			clearSupport();
			return;
		}
		if (disarmed) { _seen_disarmed = true; }
		if (_arm == arm) { return; }
		_disputed = !disarmed && (!_seen_disarmed || arm <= _highest);
		if (arm > _highest) { _highest = arm; }
		_arm = arm;
		_seen_disarmed = disarmed;
		_last = _first = 0;
		clearSupport();
	}

	void flight(const kty_flight_state_s &state) { _flight = state; }

	void capture(const QuadRateLoop::Sample &s, uint64_t sample, bool descent, uint8_t guidance, uint8_t mode, uint8_t q_reset,
		     const vehicle_local_position_s &l)
	{
		auto &d = _d;
		d = {};
		d.timestamp_sample = sample;
		d.guidance = guidance;
		d.mode = mode;
		d.descent = descent;
		d.support = NAN;
		d.tau = float(s.dynamics.tau);
		d.applied = float(s.applied.collective);
		d.applied_sample = s.applied.sample;
		d.applied_completed = s.applied.completed;
		d.valid_feedback = !s.applied.missing && d.applied_sample > _arm && d.applied_sample <= d.applied_completed
				   && d.applied_completed < s.accel_end && sample > d.applied_sample && sample - d.applied_sample == period;
		d.vertical = l.z_valid && l.v_z_valid && l.timestamp_sample == sample;
		d.up_cm = -100.f * l.z;
		d.speed_cm = -100.f * l.vz;
		d.accel_cm = float(s.up_acceleration);
		d.tilt_cos = float(s.cosine);
		d.rate = float(s.gyro.norm());
		d.reset = s.geometry_changed || _z_reset != l.z_reset_counter || _v_reset != l.vz_reset_counter || _q_reset != q_reset;
		_z_reset = l.z_reset_counter;
		_v_reset = l.vz_reset_counter;
		_q_reset = q_reset;
	}

	const kty_landing_probe_s &observe(uint64_t now, uint64_t sample, unsigned sequence, uint8_t nav, double hover)
	{
		auto &d = _d;
		d.timestamp = now;
		d.sequence = sequence;
		d.arm = _arm;
		d.nav = nav;
		d.airborne = _flight.airborne;
		d.lift_confirmed = _flight.lift_confirmed;
		d.lift_time = _flight.lift_time;
		d.landing_idle = _flight.landing_idle;
		d.hover = float(hover);
		const bool same = _arm && sample == d.timestamp_sample && sample == _flight.timestamp_sample;
		const bool fresh = same && sample > _last && currentControlState(sample, _flight.timestamp, _arm, now);
		if (!same || (!fresh && sample > _arm && (d.airborne || d.lift_confirmed || d.lift_time)
			      && (!_first || sample < _first))) { _disputed = true; }
		if (sample > _last && !_first && (d.landing_idle || (!d.airborne && (d.lift_confirmed || d.lift_time)))) { _disputed = true; }
		if (fresh && d.airborne && !_first && !_disputed) {
			if (confirmedLift(now, _arm, 0, 0, _flight) && d.lift_time == sample) {
				_first = sample;
			} else {
				_disputed = true;
			}
		}
		d.first_lift = _disputed ? 0 : _first;
		d.disputed = _disputed;
		d.reset |= !fresh || now - sample > Timing::pair_age_us;
		if (fresh) {
			if (_last && sample - _last != period) { clearSupport(); }
			_last = sample;
		}
		d.candidate = support(double(d.applied), hover, double(d.tau));
		d.reference_time = _ref_time;
		d.reference = float(_reference);
		d.drive = float(_drive);
		d.candidate_since = _since;
		return d;
	}
};
}
