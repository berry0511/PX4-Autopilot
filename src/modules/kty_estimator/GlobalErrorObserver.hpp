#pragma once

#include "GlobalStability.hpp"
#include "NavigationErrors.hpp"

namespace kty
{
// Offline PVT and Z-only paths: caller supplies the delayed sample and MAX dimension gates.
// Observe before navigation correction; never infer source eligibility from stability.
struct GlobalErrorObserver {
	NavigationErrors::Channel channel{};
	GlobalStability stability{};
	uint64_t receiver{};

	bool enabled(int axis) const
	{
		return channel.group == 3 || (axis == 2 ? channel.group == 1 : channel.group == 2);
	}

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

		channel.observe<true>(gains.valid() ? session : 0, dimensions, past, measurement, dt, gains);

		for (int i = 0; i < 3; ++i) {
			stability.axis[i].update(dt, now, enabled(i), wide, i == 2,
						 channel.position.value(i), channel.position.rate(i),
						 channel.velocity.value(i), channel.velocity.rate(i));
		}
	}
};
}
