#pragma once

#include "ObserverSection.hpp"

namespace kty
{
// Reference-domain diagnostic. Acceleration positive up in cm/s², thrust in percent.
class VerticalObserver
{
public:
	struct Estimate {
		double gain{}, force{}, hover{}, acceleration{};
	};

	bool reset(double hz, double initial = 0., double lag = .07f, double bandwidth = 2., double cutoff = 4.)
	{
		*this = {};
		const double pole = bandwidth * 10.;

		if (!(std::isfinite(hz) && std::isfinite(lag) && hz > pole && pole > 0. && lag >= 1. / hz
		      && initial >= 0. && initial <= 100. && cutoff >= 0. && cutoff < hz * .5)) {
			return false;
		}

		_dt = 1. / hz;
		_p = pole;
		_alpha = _dt * (1. / lag);
		_drive = initial;
		_gain = initial > .1 ? gravity / initial : 10.;
		_model = _gain < 10. ? 10. : _gain;
		_filter.lowpass(hz, cutoff);
		_ready = true;
		return true;
	}

	// Phase 1: consume the last completed input, never this tick's request.
	bool correct(double acceleration, Estimate &out, bool valid_input = true)
	{
		out = {};

		if (!_ready || _pending || !std::isfinite(acceleration)) {
			return invalidate();
		}

		const double measured = acceleration + gravity;

		if (valid_input && _drive_known && _drive > .01) {
			const double observed = measured / (_drive * _cosine);
			// Scalar equal-pole tracker: (D+p)^4 g = p^4 observed.
			const double fourth = ((_p * (observed - _gain) - 4. * _rate) * _p - 6. * _second)
					      * (_p * _p) - 4. * _p * _third;
			_gain += _dt * _rate;
			_rate += _dt * _second;
			_second += _dt * _third;
			_third += _dt * fourth;
		}

		if (!std::isfinite(_gain) || !std::isfinite(_rate) || !std::isfinite(_second) || !std::isfinite(_third)) {
			return invalidate();
		}

		_model = _gain < 10. ? 10. : (_gain > 1000. ? 1000. : _gain);
		const double force = _drive * _model * _cosine;
		const double residual = measured - force;
		const double filtered = _filter.apply(residual);
		const double estimate = force + filtered - gravity;

		if (!std::isfinite(estimate)) {
			return invalidate();
		}

		out = {_model, force, gravity / _model, estimate};
		_pending = true;
		return true;
	}

	// Diagnostic access to the predictor before phase two, never a control input.
	double predictedDrive() const { return _drive; }
	bool driveKnown() const { return _drive_known; }

	// Phase 2: accept the completed allocation, including a held output on divider ticks.
	// Common dt/T set by QuadRateLoop before phase two. Preserve observer state.
	void setPredictionAlpha(double alpha) { _alpha = alpha; }

	bool feedback(double thrust, double cosine, bool valid_input = true, bool stopped = false)
	{
		if (!_pending || !(thrust >= 0. && thrust <= 100. && cosine > 0. && cosine <= 1.)) {
			return invalidate();
		}

		// Unknown allocation is not zero thrust. Freeze model and gain;
		// acceleration correction remains live from the inertial sample.
		if (valid_input) {
			// One missed tick still uses the normal lag step. Fade stale
			// state with missing model time / lag; retain the old reseed at
			// one lag or on a confirmed stop. Never replay missing commands.
			if (!_drive_known && (stopped || _gap >= 1.)) {
				_drive = thrust;

			} else {
				_drive += fmax(_alpha, _gap) * (thrust - _drive);
			}

			_gap = 0.;
			_cosine = cosine;

		} else {
			_gap = fmin(1., _gap + _alpha);
		}

		_drive_known = valid_input;
		_pending = false;
		return true;
	}

private:
	bool invalidate()
	{
		*this = {};
		return false;
	}

	static constexpr double gravity = 980.665;
	double _dt{}, _p{}, _alpha{}, _gap{}, _drive{}, _cosine{1.};
	double _gain{}, _rate{}, _second{}, _third{}, _model{};
	ObserverSection _filter{};
	bool _ready{}, _pending{}, _drive_known{true};
};
}
