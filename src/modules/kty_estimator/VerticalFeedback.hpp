#pragma once

#include "GlobalFeedback.hpp"

namespace kty
{
// Offline normal Z correction after source selection (MS_Position +0x56d2).
// The caller supplies the actual gap between timer reads, NOT the age of the fix.
struct VerticalFeedback {
	double peak{}, smoothed_second{};
	float quality{};
	bool positive{};
	matrix::Vector3d body_bias{};

	GlobalFeedback prepare(NavigationErrors &nav, const GlobalErrorObserver &source, double dt,
			       double timer_gap, const matrix::Quatd *delayed_attitude)
	{
		const auto &channel = source.channel;
		const auto &bounds = source.stability.axis[2].range;
		const double span = bounds[1].width();
		const float target = static_cast<float>(span < 20. ? 100. : (20. / span) * 100.);
		quality = fmaxf(1.f, quality > target ? target :
				static_cast<float>(static_cast<double>(quality) + .7 * dt * static_cast<double>(target - quality)));
		smoothed_second += .2 * dt * (channel.position.second(2) - smoothed_second);
		const double extreme = fmax(bounds[1].hi, -bounds[1].lo);
		peak = peak > extreme ? peak + dt * (extreme - peak) : extreme;

		const double weight = span < 15. ? 1. : 15. / span;
		const double kp = weight * static_cast<double>(nav.gains.z_s);
		const double kv = weight * static_cast<double>(nav.gains.z_v);
		nav.accumulated(2) += channel.position.rate(2) * dt;
		double error = nav.accumulated(2);

		if (kp > .001) {
			const double limit = fmax(100., 2. * peak / kp);
			error = fmax(-limit, fmin(limit, error));
		}

		double az{};

		if (bounds[2].width() < 25.) {
			if (bounds[1].lo > 1.) {
				positive = true;

			} else if (bounds[1].hi < -1.) {
				positive = false;
			}

			const double rate = fmax(-20., fmin(20., channel.velocity.rate(2)));
			az = rate * ((-.08 * dt) * (1. + fmin(3., timer_gap * timer_gap)));
		}

		// MAX initializes the lookup destination to identity. No PX4 NED conversion here.
		if (delayed_attitude) {
			const auto &q = *delayed_attitude;
			const double w = q(0), x = q(1), y = q(2), z = q(3);
			body_bias += matrix::Vector3d{2. * (x * z - w * y), 2. * (y * z + w * x),
						     w * w - x * x - y * y + z * z} * az;

		} else {
			body_bias(2) += az;
		}

		return GlobalFeedback({0., 0., dt * kp * error}, {0., 0., dt * kv * channel.velocity.value(2)},
				      az, channel.delay, nav.gains);
	}
};
}
