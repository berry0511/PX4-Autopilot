#pragma once

#include "GlobalErrorObserver.hpp"

namespace kty
{
// Offline MS_Position global ENU sv_xy / sv_xyz branches only.
// One instance per uninterrupted sensor binding. Never use MAX packet age for output authorization.
struct GlobalPvtGate {
	struct Packet {
		bool readable{}, available{}, xyz{};
		uint64_t stamp{};
		double interval{}, delay{}, xy_trust{}, z_trust{}, z_lt_trust{};
		matrix::Vector3d position{}, velocity{};
		PvtInput::Local map{};
	};

	uint64_t stamp{};
	bool outer{}, changed{}, expired{}, xy{}, z{}, global{}, wide{};
	double delay{}, xy_trust{}, z_trust{}, z_lt_trust{};
	matrix::Vector3d position{}, previous_velocity{};
	PvtInput::Local map{};

	void update(uint64_t now, const Packet &p)
	{
		changed = expired = false;
		outer = p.readable && p.available && p.interval > 0.;

		if (!outer) {
			global = false;

		} else if (p.stamp == stamp) {
			// MAX checks age only on a repeated report. Exactly two seconds is retained.
			expired = now > stamp && now - stamp > 2000000ULL;
			outer = !expired;
		}

		if (!outer) {
			xy = z = wide = false;
			position.zero();
			return;
		}

		if (p.stamp == stamp) {
			return;
		}

		stamp = p.stamp;
		changed = true;
		delay = p.delay;
		xy_trust = p.xy_trust;
		z_trust = p.z_trust;
		z_lt_trust = p.z_lt_trust;
		map = p.map;

		for (int i = 0; i < (p.xyz ? 3 : 2); ++i) {
			if (!(i == 2 ? z : xy)) {
				position(i) = p.position(i);
				previous_velocity(i) = p.velocity(i);
			}

			position(i) += .5 * p.interval * (p.velocity(i) + previous_velocity(i));
			position(i) += .07 * p.interval * (p.position(i) - position(i));
			previous_velocity(i) = p.velocity(i);
		}

		xy = global = wide = true;
		z = p.xyz;
	}

	void observe(GlobalErrorObserver &observer, GlobalSelection::Slot &slot, uint64_t session,
		     const NavigationErrors::Sample *past, double dt, const NavigationErrors::Gains &gains, uint64_t now) const
	{
		observer.observe(session, outer && xy ? (z ? 3 : 2) : 0, past, position, dt, gains, now, wide);
		observer.channel.delay = observer.channel.group ? delay : 0.;
		slot.global = global;
		slot.xy = xy && observer.channel.group >= 2;
		slot.z = z && observer.channel.group == 3;
		slot.xy_trust = xy_trust;
		slot.z_trust = z_trust;
		slot.map = map;
		observer.stability.copyTo(slot);
	}
};
}
