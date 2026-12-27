#pragma once

#if !defined(KTY_SITL_RECEIPTS) || !defined(CONFIG_ARCH_BOARD_PX4_SITL)
#error Landing probe is for diagnostic SITL only
#endif

#include <lib/kty/FlightEvidence.hpp>
#include <lib/kty/Timing.hpp>
#include <uORB/topics/kty_landing_probe.h>
#include "QuadRateLoop.hpp"

namespace kty
{
// Passive only. Does not read the platform land detector, flight truth or the output of this probe.
class SitlLandingProbe
{
	static constexpr unsigned count = Timing::observer_hz;
	static_assert(count == 250 && Timing::control_divisor == 1, "SITL cadence");
	static constexpr uint64_t period = Timing::period_us;
	double _z[count]{}, _v[count]{}, _integral{}, _drive{}, _reference{};
	unsigned _pos{}, _n{};
	uint64_t _stable{}, _since{}, _ref_time{}, _arm{}, _last{}, _first{};
	uint8_t _guidance{}, _z_reset{}, _v_reset{}, _q_reset{};
	bool _seeded{}, _seen_disarmed{}, _disputed{};
	kty_landing_probe_s _d{};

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

		if (_guidance != d.guidance) {
			_guidance = d.guidance;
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
	void epoch(uint64_t arm)
	{
		if (!arm) { _seen_disarmed = true; }
		if (_arm == arm) { return; }
		_arm = arm;
		_disputed = !_seen_disarmed;
		_seen_disarmed = !arm;
		_last = _first = 0;
		clearSupport();
	}

	void capture(const QuadRateLoop::Sample &s, uint64_t sample, bool descent, uint8_t guidance, uint8_t q_reset,
		     const vehicle_local_position_s &l)
	{
		auto &d = _d;
		d = {};
		d.timestamp_sample = sample;
		d.guidance = guidance;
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

	const kty_landing_probe_s &observe(uint64_t now, uint64_t sample, unsigned sequence, uint8_t nav, bool airborne, double hover)
	{
		auto &d = _d;
		d.timestamp = now;
		d.sequence = sequence;
		d.arm = _arm;
		d.nav = nav;
		d.airborne = airborne;
		d.hover = float(hover);
		const bool fresh = _arm && sample == d.timestamp_sample && sample > _last && currentControlState(sample, now, _arm, now);
		if (airborne && (!fresh || now - sample > Timing::pair_age_us) && (!_first || sample < _first)) { _disputed = true; }
		if (fresh && airborne && !_first && !_disputed) { _first = sample; }
		d.first_lift = _first;
		d.disputed = _disputed;
		d.reset |= !fresh || now - sample > Timing::pair_age_us || sample - _last != period;
		if (fresh) { _last = sample; }
		d.candidate = support(double(d.applied), hover, double(d.tau));
		d.reference_time = _ref_time;
		d.reference = float(_reference);
		d.drive = float(_drive);
		d.candidate_since = _since;
		return d;
	}
};
}
