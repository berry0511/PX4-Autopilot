#pragma once

#include "GlobalErrorObserver.hpp"

namespace kty
{
// Offline MS_Position normal correction branch. Inputs are already weighted
// corrections, not the raw innovations or the controller's acceleration.
struct GlobalFeedback {
	matrix::Vector3d shift{}, velocity{}, filtered{};
	double acceleration_z{}, delay_z{};

	GlobalFeedback(const matrix::Vector3d &dp, const matrix::Vector3d &dv, double az,
		       double z_delay, const NavigationErrors::Gains &gains) :
		shift(dp), velocity(dv), acceleration_z(az), delay_z(z_delay)
	{
		// XY is referenced to now. Z starts at the selected sensor's delayed epoch.
		shift(2) += z_delay * (dv(2) - .5 * az * z_delay);
		velocity(2) -= az * z_delay;

		for (int i = 0; i < 3; ++i) {
			const float pole = i == 2 ? gains.z_pos_fil : gains.xy_pos_fil;
			filtered(i) = shift(i) - velocity(i) * static_cast<double>(2.f / pole);
		}
	}

	void apply(InertialPrediction &state, NavigationErrors &nav, double dt) const
	{
		state.position += shift;
		state.position(2) -= velocity(2) * delay_z;
		state.velocity += velocity;
		nav.accumulated -= filtered;
		unsigned index = nav.history.get_newest_index();

		for (unsigned n = 1; n <= NavigationErrors::capacity; ++n) {
			auto &entry = nav.history[index];

			if (!entry.time_us) {
				break;
			}

			const double age = (n + (nav.phase >= 5 ? 1u : 0u)) * (10. * dt);
			entry.position += shift - velocity * age;
			entry.position(2) -= .5 * acceleration_z * age * age;
			entry.velocity += velocity;
			entry.velocity(2) += acceleration_z * age;
			index = nav.history.prev(index);
		}
	}

	// Call once per eligible peer, including peers other than the correction source.
	void applyPeer(GlobalErrorObserver &peer) const
	{
		auto &c = peer.channel;

		for (int i = 0; i < 3; ++i) {
			auto &axis = peer.stability.axis[i];

			if (!axis.present || !c.group || (i == 2 && c.group != 3)) {
				continue;
			}

			c.previous(i) -= shift(i) - velocity(i) * c.delay;
			c.position.value(i) -= filtered(i);
			c.position.rate(i) -= velocity(i);
			c.velocity.value(i) -= velocity(i);
			c.bounds[i].high -= velocity(i);
			c.bounds[i].low -= velocity(i);
			axis.range[0].hi -= filtered(i);
			axis.range[0].lo -= filtered(i);
			axis.range[1].hi -= velocity(i);
			axis.range[1].lo -= velocity(i);

			if (i == 2) {
				c.velocity.rate(i) += acceleration_z;
				axis.range[2].hi += acceleration_z;
				axis.range[2].lo += acceleration_z;
			}
		}
	}
};
}
