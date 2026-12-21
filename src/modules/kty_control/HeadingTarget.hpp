#pragma once

#include <cmath>
#include <matrix/math.hpp>

namespace kty
{
// MAX reference domain: FLU cm/s -> ENU cm/s. This is a target, not a measured yaw.
struct HeadingTarget {
	matrix::Vector2<double> velocity{};
	double roll{}, pitch{};
	bool valid{};
};

inline HeadingTarget headingTarget(matrix::Vector2<double> body, double tracker_yaw, double alignment,
				   double speed_limit, double roll_limit, double pitch_limit)
{
	const double yaw = tracker_yaw + alignment;
	const double speed = body.norm();

	if (!std::isfinite(speed) || !std::isfinite(yaw) || !std::isfinite(speed_limit)
	    || !std::isfinite(roll_limit) || !std::isfinite(pitch_limit)) {
		return {};
	}

	if (speed_limit > 0. && speed > speed_limit) {
		body *= speed_limit / speed;
	}

	const auto limit = [](double x) { return x >= 0. && x < .05 ? .05 : x; };
	const matrix::Vector2<double> velocity = matrix::Dcm2<double>(yaw) * body;
	return {velocity, limit(roll_limit), limit(pitch_limit), velocity.isAllFinite()};
}
}
