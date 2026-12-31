#pragma once

#include <lib/kty/Timing.hpp>
#include "ObserverSection.hpp"
#include "RateSpectrum.hpp"

namespace kty
{
// Ordinary multicopter only, second-order LPs, fixed or adaptive notches.
class RateObserver
{
public:
	struct Profile {
		double hz{Timing::observer_hz}, lag{.07f}, effectiveness{5.5}, rate_hz{12.}, disturbance_hz{7.};
		double center[2]{}, width[2]{};

		static Profile yaw(double frequency)
		{
			Profile p{};
			p.hz = frequency;
			p.lag = 1. / frequency;
			p.effectiveness = 1.;
			p.disturbance_hz = 8.;
			return p;
		}
	};

	struct Estimate {
		double rate{}, disturbance{}, filtered{}, derivative{}, acceleration{}, power{};
	};

	bool reset(const Profile &p)
	{
		*this = {};

		if (!(std::isfinite(p.hz) && std::isfinite(p.lag) && std::isfinite(p.effectiveness)
		      && p.effectiveness > 0. && p.lag >= 1. / p.hz && p.rate_hz > .0001 && p.rate_hz < p.hz * .5
		      && p.disturbance_hz > .0001 && p.disturbance_hz < p.hz * .5)) {
			return false;
		}

		for (auto &path : _paths) {
			path[0].lowpass(p.hz, p.rate_hz);

			for (int i = 0; i < 2; ++i) {
				if (!path[i + 1].notch(p.hz, p.center[i], p.width[i])) {
					return false;
				}
			}
		}

		_disturbance_filter.lowpass(p.hz, p.disturbance_hz);
		_hz = p.hz;
		_dt = 1. / p.hz;
		_alpha = _dt * (1. / p.lag);
		_gain = p.effectiveness;
		_ready = true;
		return true;
	}

	// Only the actuator basis changed; keep the rate, disturbance and filters.
	void setEffectiveness(double gain) { _gain = gain; }

	bool correct(double measured, bool airborne, Estimate &out)
	{
		out = {};

		if (!_ready || _pending || !std::isfinite(measured)) {
			return invalidate();
		}

		const double error = measured - _rate;
		const double dr = correction(_paths[0], error);
		const double dd = correction(_paths[1], (error - _residual) * _hz, &_spectral_input);
		_residual = error - dr;
		_rate += dr;
		_disturbance += dd;
		const double filtered = _disturbance_filter.apply(_disturbance);
		const double derivative = airborne ? (filtered - _last_filtered) * _hz : 0.;
		_last_filtered = filtered;
		const double acceleration = _power + _disturbance;

		if (!std::isfinite(_rate) || !std::isfinite(_residual) || !std::isfinite(acceleration)
		    || !std::isfinite(filtered) || !std::isfinite(derivative)) {
			return invalidate();
		}

		out = {_rate, _disturbance, filtered, derivative, acceleration, _power};
		_pending = true;
		return true;
	}

	// Retune after this correction, before the next tick, using the last allocation gain.
	bool correctAdaptive(double measured, bool airborne, Estimate &out, RateSpectrum &spectrum,
			     const RateSpectrum::Basis &basis, double manual = 0.)
	{
		if (!correct(measured, airborne, out) || !spectrum.update(basis, _spectral_input, _hz, _gain * _scale, manual)) {
			return invalidate();
		}

		for (unsigned i = 0; i < 2; ++i) {
			const auto &b = spectrum.band(i);
			auto &stage = _paths[1][i + 1];
			// A band beyond the filter guard is bypassed but remains tracked.
			stage.retune(_hz, b.center, b.width);
			_paths[0][i + 1].copyCoefficients(stage);
		}

		return true;
	}

	// MAX model-domain allocation result, not a motor command or a PWM value.
	// Common dt/T set by QuadRateLoop before phase two. Preserve observer state.
	void setPredictionAlpha(double alpha) { _alpha = alpha; }

	bool feedback(double realized, double gain_scale, bool valid_input = true)
	{
		if (!_pending || !std::isfinite(realized) || !(gain_scale > 0.) || !std::isfinite(gain_scale)) {
			return invalidate();
		}

		_scale = gain_scale;
		// No allocation measurement: correct from gyro, do not repeatedly
		// inject a stale torque or infer that the motor stopped.
		_rate += _dt * (_power + _disturbance);
		if (valid_input) {
			_power += _alpha * (_gain * gain_scale * realized - _power);
		}
		_pending = false;

		if (!std::isfinite(_rate) || !std::isfinite(_power)) {
			return invalidate();
		}

		return true;
	}

private:
	static double correction(ObserverSection (&path)[3], double x, double *low = nullptr)
	{
		x = path[0].apply(x);

		if (low) {
			*low = x;
		}

		x = path[2].apply(path[1].apply(x));

		for (auto &stage : path) {
			stage.subtract(x);
		}

		return x;
	}

	bool invalidate()
	{
		*this = {};
		return false;
	}

	ObserverSection _paths[2][3]{}, _disturbance_filter{};
	double _spectral_input{}, _scale{1.};
	double _hz{}, _dt{}, _alpha{}, _gain{};
	double _rate{}, _power{}, _residual{}, _disturbance{}, _last_filtered{};
	bool _ready{}, _pending{};
};
}
