#pragma once

#include <matrix/math.hpp>

namespace kty
{
// Ordinary MAX 4X reference, default lift curve and yaw priority. Not PX4 motor ordering.
struct QuadAllocation {
	enum class Spin { Reference, X500 };
	matrix::Vector3d realized{};
	double collective{}, rotor[4]{}, rp_scale{}, yaw_scale{};

	static bool solve(double throttle, double hover, const matrix::Vector3d &request, QuadAllocation &result,
			  Spin spin = Spin::Reference)
	{
		result = {};
		if (!(throttle >= 0. && std::isfinite(throttle) && hover >= 0. && std::isfinite(hover))
		    || !request.isAllFinite()) {
			return false;
		}

		constexpr double floor_pct = 10., span = 90., half = span * .5;
		constexpr double linear = static_cast<double>(1.f - .2f);
		constexpr double full = .95f;
		constexpr double curvature = (1. - linear * full) / (full * full);
		const auto slope = [](double lift) {
			return sqrt(linear * linear + 4. * curvature * fmax(0., lift / span));
		};

		// Work above idle. Collective may move before roll/pitch are scaled together.
		double center = fmin(throttle, 100.) * .01 * span;
		const double lift_limit = fmin(half, .85 * fmin(hover, 100.) * .01 * span);
		const double peak = fabs(request(0)) + fabs(request(1));

		if (!std::isfinite(peak)) {
			return false;
		}

		if (center > half) {
			center = fmin(center, span - fmin(peak, half));

		} else {
			center = fmax(center, fmin(peak, lift_limit));
		}

		const double margin = fmin(center, span - center);
		const double rp = peak > margin ? margin / peak : 1.;
		const double a = (request(0) - request(1)) * rp;
		const double b = (request(0) + request(1)) * rp;
		const double offsets[4]{a, b, -a, -b};
		double sum{};

		for (double offset : offsets) {
			sum += 2. / slope(center + offset);
		}

		// The nonlinear yaw conversion affects the rotors, not the returned model torque.
		// The x500 has the opposite propeller spin at every corresponding arm.
		// Change the mixer basis before saturation, not the body feedback sign.
		const double yaw = (spin == Spin::X500 ? -request(2) : request(2)) * (4. / sum);
		const double twist[4]{-yaw, yaw, -yaw, yaw};
		double lower = 100., upper = 100.;

		for (int i = 0; i < 4; ++i) {
			const double lift = center + offsets[i] + twist[i];

			if (twist[i] > 0.) {
				upper = fmin(upper, span - lift);

			} else {
				lower = fmin(lower, lift);
			}
		}

		center += fmax(0., fmin(lift_limit - center, fmin(-lower, upper)));
		double scale = 1.;

		for (int i = 0; i < 4; ++i) {
			const double lift = center + offsets[i];
			const double room = twist[i] > 0. ? span - lift : lift;

			if (fabs(twist[i]) > room + static_cast<double>(.01f)) {
				scale = fmin(scale, fmax(0., room / fabs(twist[i])));
			}
		}

		QuadAllocation next{};
		next.collective = center / span * 100.;
		next.realized = matrix::Vector3d{request(0) * rp, request(1) * rp, request(2) * scale};
		next.rp_scale = rp;
		next.yaw_scale = scale;

		for (int i = 0; i < 4; ++i) {
			const double lift = center + offsets[i] + scale * twist[i];
			next.rotor[i] = floor_pct + span * (slope(lift) - linear) / (2. * curvature);

			if (!(next.rotor[i] >= 0. && next.rotor[i] <= 100.)) {
				return false;
			}
		}

		result = next;
		return true;
	}
};
}
