#pragma once

#include <cmath>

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
		_filter = cutoff > .0001;

		if (_filter) {
			const double w = tan(M_PI / (hz / cutoff));
			const double damp = 2. * cos(M_PI / 4.) * w;
			const double scale = 1. / (1. + damp + w * w);
			_b = w * w * scale;
			_a1 = 2. * (w * w - 1.) * scale;
			_a2 = (1. - damp + w * w) * scale;
		}

		_ready = true;
		return true;
	}

	// Phase 1: consume the last completed input, never this tick's request.
	bool correct(double acceleration, Estimate &out)
	{
		out = {};

		if (!_ready || _pending || !std::isfinite(acceleration)) {
			return invalidate();
		}

		const double measured = acceleration + gravity;

		if (_drive > .01) {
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
		const double filtered = _filter ? _b * (residual + 2. * _x1 + _x2) - _a1 * _y1 - _a2 * _y2 : residual;
		_x2 = _filter ? _x1 : residual;
		_y2 = _filter ? _y1 : filtered;
		_x1 = residual;
		_y1 = filtered;
		const double estimate = force + filtered - gravity;

		if (!std::isfinite(estimate)) {
			return invalidate();
		}

		out = {_model, force, gravity / _model, estimate};
		_pending = true;
		return true;
	}

	// Phase 2: accept the completed allocation, including a held output on divider ticks.
	bool feedback(double thrust, double cosine)
	{
		if (!_pending || !(thrust >= 0. && thrust <= 100. && cosine > 0. && cosine <= 1.)) {
			return invalidate();
		}

		_drive += _alpha * (thrust - _drive);
		_cosine = cosine;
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
	double _dt{}, _p{}, _alpha{}, _drive{}, _cosine{1.};
	double _gain{}, _rate{}, _second{}, _third{}, _model{};
	double _b{}, _a1{}, _a2{}, _x1{}, _x2{}, _y1{}, _y2{};
	bool _ready{}, _pending{}, _filter{};
};
}
