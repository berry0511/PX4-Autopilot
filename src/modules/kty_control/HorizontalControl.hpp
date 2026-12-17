#pragma once

#include <float.h>
#include <matrix/math.hpp>

namespace kty
{
// Default MAX position hold and velocity branches, ENU cm and seconds.
class HorizontalControl
{
	using V = matrix::Vector2<double>;
	using D = matrix::Dcm2<double>;
	static constexpr double g = 980.665;

public:
	struct Input {
		V position{}, velocity{}, goal{}, wind{}; // goal: cm or cm/s; wind: estimated cm/s²
		double roll_limit{-1.}, pitch_limit{-1.};
		bool speed_mode{};

		bool valid() const
		{
			return position.isAllFinite() && velocity.isAllFinite() && goal.isAllFinite()
			       && std::isfinite(wind.norm()) && std::isfinite(roll_limit) && std::isfinite(pitch_limit)
			       && roll_limit < M_PI_2 && pitch_limit < M_PI_2;
		}
	};

	struct Output {
		V velocity{}, acceleration{}, tilt{};
	};

	bool advance(const Input &in, bool airborne, double yaw, double tracker_rate, Output &out)
	{
		out = {};

		if (!in.valid() || !std::isfinite(yaw) || !std::isfinite(tracker_rate)) {
			return false;
		}

		if (!airborne) {
			return true;
		}

		V feed{};

		if (in.speed_mode) {
			out.velocity = in.goal;
			const V &v = in.goal.norm_squared() > in.velocity.norm_squared() ? in.velocity : in.goal;
			feed = V{-v(1), v(0)} * tracker_rate;

		} else {
			const V error = in.goal - in.position;
			const double r = error.norm();

			if (r * r * r >= DBL_EPSILON) {
				const V n = error / r;
				const double dr = -n.dot(in.velocity);
				const double f = tanh(r / 200.);
				out.velocity = n * (200. * f);
				feed = (n * ((1. - f * f) * dr) - (in.velocity + n * dr) * (200. * f / r)) * .5;
			}
		}

		const V dv = out.velocity - in.velocity;
		const double speed = dv.norm();
		const double gain = in.speed_mode ? 4. : 2.;
		out.acceleration = feed;

		if (speed * speed >= DBL_EPSILON) {
			out.acceleration += dv * (600. * tanh(gain * speed / 600.) / speed);
		}

		// MAX commands T3 directly, not the integrated jerk state.
		const double wind = in.wind.norm();

		if (wind < 300.) {
			_heading = yaw;

		} else {
			_heading += tracker_rate / 400.;
			_heading = wrap(_heading + (2.5 / wind) * wrap(yaw - _heading));
		}

		const D inverse(-_heading);
		V body = inverse * out.acceleration;

		if (in.speed_mode && in.roll_limit > 0.) {
			const double side = g * tan(in.roll_limit);

			if (in.pitch_limit > 0.) {
				const V center = D(-yaw) * feed;
				const V limit{g * tan(in.pitch_limit), side};

				for (int i = 0; i < 2; ++i) {
					body(i) = fmax(center(i) - limit(i), fmin(center(i) + limit(i), body(i)));
				}

			} else if (body.norm() > side) {
				body *= side / body.norm();
			}
		}

		body -= inverse * in.wind;
		out.tilt = V{atan2(-body(1), g), atan2(body(0), g)};
		constexpr double max_lean = 35.f * .0174532925f;
		const double angle = out.tilt.norm();

		if (angle > max_lean) {
			out.tilt *= max_lean / angle;
		}

		return out.velocity.isAllFinite() && out.acceleration.isAllFinite() && out.tilt.isAllFinite();
	}

private:
	// Preserve both endpoints: the reference uses strict comparisons at +/-pi.
	static double wrap(double angle)
	{
		const double r = fmod(angle, 2. * M_PI);
		return fabs(r) > M_PI ? r - copysign(2. * M_PI, r) : r;
	}

	double _heading{};
};
}
