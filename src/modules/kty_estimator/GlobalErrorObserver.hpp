#pragma once

#include "GlobalStability.hpp"
#include "NavigationErrors.hpp"

namespace kty
{
// Offline PVT path only: caller supplies the delayed sample and MAX dimension gates.
// Observe before navigation correction; never infer source eligibility from stability.
struct GlobalErrorObserver {
	NavigationErrors::Channel channel{};
	GlobalStability stability{};
	uint64_t receiver{};

	void observe(uint64_t session, int dimensions, const NavigationErrors::Sample *past,
		     const matrix::Vector3d &measurement, double dt, const NavigationErrors::Gains &gains,
		     uint64_t now, bool wide)
	{
		if (receiver && session && session != receiver) {
			// KTY session boundary: do not reuse a previous receiver's reference.
			stability = {};
		}

		if (session) {
			receiver = session;
		}

		channel.observe(gains.valid() ? session : 0, dimensions, past, measurement, dt, gains);

		for (int i = 0; i < 3; ++i) {
			const bool enabled = channel.group == 3 || (channel.group == 2 && i != 2);
			stability.axis[i].update(dt, now, enabled, wide, i == 2,
						 channel.position.value(i), channel.position.rate(i),
						 channel.velocity.value(i), channel.velocity.rate(i));
		}
	}
};
}
