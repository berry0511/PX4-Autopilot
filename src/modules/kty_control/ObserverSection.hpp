#pragma once

#include <cmath>

namespace kty
{
// Direct form I. Both delays on both sides move with the observer's residual origin.
class ObserverSection
{
public:
	// Only the offline magnetic path requests MS_AttitudeHeading rounding.
	template<bool Magnetic = false>
	void lowpass(double hz, double cutoff, double pole_fraction = .25)
	{
		*this = {};

		if (cutoff > .0001) {
			const double w = tan(M_PI / (hz / cutoff));
			const double pole = 2. * cos(M_PI * pole_fraction);
			const double damp = pole * w;
			const double plus = Magnetic ? ::fma(w, pole, 1.) : 1. + damp;
			const double minus = Magnetic ? ::fma(w, -pole, 1.) : 1. - damp;
			const double scale = 1. / (plus + w * w);
			_b = w * w * scale;
			_mid = 2.;
			_a1 = 2. * (w * w - 1.) * scale;
			_a2 = (minus + w * w) * scale;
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

	template<bool Magnetic = false>
	double apply(double x)
	{
		double y = x;

		if (_b > 0.) {
			if constexpr (Magnetic) {
				// +0x740..0x7a4: first feedback product rounds before the two fused operations.
				const double sum = ::fma(_mid, _x1, x) + _x2;
				y = ::fma(-_a2, _y2, ::fma(_b, sum, -_a1 * _y1));

			} else {
				y = _b * (x + _mid * _x1 + _x2) - _a1 * _y1 - _a2 * _y2;
			}
		}

		_x2 = _b > 0. ? _x1 : x;
		_y2 = _b > 0. ? _y1 : y;
		_x1 = x;
		_y1 = y;
		return y;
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
