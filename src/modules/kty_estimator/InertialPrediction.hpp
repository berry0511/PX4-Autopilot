#pragma once

#include <cmath>
#include <matrix/math.hpp>

namespace kty
{
// MS_Position propagation only. ENU, cm; no observation or controller filters.
struct InertialPrediction {
	matrix::Vector3d position{}, velocity{}, previous{};

	void advance(const matrix::Vector3d &acceleration, double dt, bool xy, bool z)
	{
		for (int i = 0; i < 3; ++i) {
			if (i == 2 ? z : xy) {
				position(i) += velocity(i) * dt + dt * (dt * (0.5 * acceleration(i)));
				velocity(i) += 0.5 * (acceleration(i) + previous(i)) * dt;

			} else {
				position(i) = velocity(i) = 0.;
			}
		}

		previous = acceleration;
	}

	bool predict(const matrix::Quatd &attitude, const matrix::Vector3d &specific_frd, double dt, int group)
	{
		const auto ned = attitude.rotateVector(specific_frd) * 100.;
		const matrix::Vector3d acceleration{ned(1), ned(0), -ned(2) - 980.665};

		if (!acceleration.isAllFinite() || !(dt > 0.) || !std::isfinite(dt)) {
			*this = {};
			return false;
		}

		advance(acceleration, dt, group == 2 || group == 3, group == 1 || group == 3);

		if (!position.isAllFinite() || !velocity.isAllFinite()) {
			*this = {};
			return false;
		}

		return true;
	}
};
}
