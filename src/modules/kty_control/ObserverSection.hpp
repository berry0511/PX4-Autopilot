#pragma once

#include <cmath>

namespace kty
{
// Direct form I. Both delays on both sides move with the observer's residual origin.
class ObserverSection
{
public:
	void lowpass(double hz, double cutoff, double pole_fraction = .25)
	{
		*this = {};

		if (cutoff > .0001) {
			const double w = tan(M_PI / (hz / cutoff));
			const double damp = 2. * cos(M_PI * pole_fraction) * w;
			const double scale = 1. / (1. + damp + w * w);
			_b = w * w * scale;
			_mid = 2.;
			_a1 = 2. * (w * w - 1.) * scale;
			_a2 = (1. - damp + w * w) * scale;
		}
	}

	bool notch(double hz, double center, double width)
	{
		*this = {};
		return retune(hz, center, width);
	}

	// A moving band changes coefficients, not the input/output delays.
	bool retune(double hz, double center, double width)
	{
		_b = 0.;

		if (fabs(center) <= 0. && fabs(width) <= 0.) {
			return true;
		}

		if (!(center > 0. && width > 0. && hz > 2.2 * (center + .5 * width))) {
			return false;
		}

		const double w = tan(M_PI * width / hz);
		_b = 1. / (1. + w);
		_mid = -2. * cos(2. * M_PI * center / hz);
		_a1 = _mid * _b;
		_a2 = (1. - w) * _b;
		return true;
	}

	void copyCoefficients(const ObserverSection &from)
	{
		_b = from._b;
		_mid = from._mid;
		_a1 = from._a1;
		_a2 = from._a2;
	}

	double apply(double x)
	{
		const double y = _b > 0. ? _b * (x + _mid * _x1 + _x2) - _a1 * _y1 - _a2 * _y2 : x;
		_x2 = _b > 0. ? _x1 : x;
		_y2 = _b > 0. ? _y1 : y;
		_x1 = x;
		_y1 = y;
		return y;
	}

	// Unity DC gain sections only. Preserve the current coefficients.
	void seed(double value)
	{
		_x1 = _x2 = _y1 = _y2 = value;
	}

	void subtract(double correction)
	{
		_x1 -= correction;
		_x2 -= correction;
		_y1 -= correction;
		_y2 -= correction;
	}

private:
	double _b{}, _mid{}, _a1{}, _a2{}, _x1{}, _x2{}, _y1{}, _y2{};
};
}
