#pragma once

#include <matrix/math.hpp>

namespace kty
{
// Equal-pole fourth-order tracker. Unlike a cascade of PX4 low-pass
// filters, the derivative states survive the acquisition gain transition.
struct TrackingDifferentiator {
	matrix::Vector3d value{}, rate{}, second{}, third{};

	bool updateAxes(const matrix::Vector3d &input, double dt, double xy, double z)
	{
		if (!(dt > 0. && xy > 0. && z > 0. && dt * xy < 1. && dt * z < 1.) || !input.isAllFinite()) {
			return false;
		}

		for (int i = 0; i < 3; ++i) {
			const double p = i == 2 ? z : xy;
			const double fourth = (((input(i) - value(i)) * p - rate(i) * 4.) * p - second(i) * 6.)
					      * (p * p) - third(i) * (4. * p);
			value(i) += rate(i) * dt;
			rate(i) += second(i) * dt;
			second(i) += third(i) * dt;
			third(i) += fourth * dt;
		}

		return value.isAllFinite() && rate.isAllFinite() && second.isAllFinite() && third.isAllFinite();
	}

	bool update(const matrix::Vector3d &input, double dt, double p)
	{
		if (!(dt > 0. && p > 0. && dt * p < 1.) || !input.isAllFinite()) {
			return false;
		}

		// (D + p)^4 value = p^4 input. All derivatives use pre-step state.
		const matrix::Vector3d fourth = (((input - value) * p - rate * 4.) * p
					       - second * 6.) * (p * p) - third * (4. * p);
		value += rate * dt;
		rate += second * dt;
		second += third * dt;
		third += fourth * dt;
		return value.isAllFinite() && rate.isAllFinite() && second.isAllFinite() && third.isAllFinite();
	}
};
}
