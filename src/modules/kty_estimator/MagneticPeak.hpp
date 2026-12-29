#pragma once

#include <matrix/math.hpp>
#include <stdint.h>

namespace kty
{
// Read-only diagnostic for magnetic slot 1. No extra trigonometry on the
// scoring path. Retain one positive envelope expansion per report window.
class MagneticPeak
{
	using V = matrix::Vector3d;
	using Q = matrix::Quatd;

public:
	void clear()
	{
		_last = 0;
		_peak = 0;
	}

	// Same half-turn convention as MagneticInputs::Slot::updateScore.
	static double angle(double diff)
	{
		return diff > M_PI || diff < -M_PI ? matrix::wrap_pi(diff) : diff;
	}

	static double growth(double delta, double low, double high, double dt)
	{
		const double rate = angle(delta) * (1. / dt);
		const double excess = rate > high ? rate - high : (rate < low ? low - rate : 0.);
		return (1. - .8 * dt) * excess;
	}

	void expire(uint64_t now, uint64_t allowed)
	{
		if (_last && (now < _last || now - _last > allowed)) { clear(); }
	}

	void observe(uint64_t sample, uint32_t gyro, uint32_t accel, uint32_t device, uint8_t calibration,
		     const V &field, const Q &alignment, double delta, double expansion)
	{
		if (!device || !sample || !gyro || !accel || gyro > UINT16_MAX || accel > UINT16_MAX
		    || !std::isfinite(expansion) || !std::isfinite(delta)) {
			clear();
			return;
		}

		if (!_last || sample <= _last || sample - _last != gyro || device != _device || calibration != _calibration) {
			clear();

		} else if (expansion > 0. && (!_peak || expansion > _expansion)) {
			_peak = sample;
			_expansion = expansion;
			_delta = delta;
			_before = _previous;
			_after = field;
			_alignment = alignment;
			_gyro_us = gyro;
			_prior_us = _accel;
		}

		_last = sample;
		_accel = accel;
		_previous = field;
		_device = device;
		_calibration = calibration;
	}

	template<typename Report>
	void report(Report &d)
	{
		// Preserve the preceding vector across ordinary publication boundaries.
		d.peak_sample = 0;
		d.peak_rate = d.peak_field = d.expansion = NAN;
		d.gyro_us = d.prior_accel_us = 0;

		if (!_peak) { return; }

		const uint64_t stamp = _peak;
		_peak = 0;
		const auto a = _alignment.rotateVector(_before);
		const auto b = _alignment.rotateVector(_after);

		if (!a.isAllFinite() || !b.isAllFinite() || hypot(a(0), a(1)) <= 1.e-6 || hypot(b(0), b(1)) <= 1.e-6) {
			return;
		}

		const double field = angle(atan2(b(1), b(0)) - atan2(a(1), a(0)));
		constexpr double deg = 180. / M_PI;
		d.peak_rate = float(angle(_delta) * deg * 1.e6 / _gyro_us);
		d.peak_field = float(field * deg * 1.e6 / _gyro_us);
		d.expansion = float(_expansion * deg);
		d.gyro_us = _gyro_us;
		d.prior_accel_us = _prior_us;
		d.peak_sample = stamp;
	}

private:
	uint64_t _last{}, _peak{};
	V _previous{}, _before{}, _after{};
	Q _alignment{};
	double _delta{}, _expansion{};
	uint32_t _device{};
	uint16_t _gyro_us{}, _prior_us{}, _accel{};
	uint8_t _calibration{};
};
}
