#pragma once

#include "GlobalErrorObserver.hpp"

namespace kty
{
// Offline MS_Position ENU global sv_xy / sv_xyz and position-only s_z.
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

	enum class Source : uint8_t { Global = 0, Relative = 1, Range = 2 };

private:
	bool accept(uint64_t now, const Packet &p)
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
			return false;
		}

		if (p.stamp == stamp) {
			return false;
		}

		stamp = p.stamp;
		changed = true;
		delay = p.delay;
		xy_trust = p.xy_trust;
		z_trust = p.z_trust;
		z_lt_trust = p.z_lt_trust;
		return true;
	}

public:
	// +21b0 loads Z directly. No horizontal or velocity observation is implied.
	void updateZ(uint64_t now, const Packet &p, Source type)
	{
		if (!accept(now, p)) {
			return;
		}

		position(2) = p.position(2);
		z = true;
		xy = false;
		global = type == Source::Global;
		wide = global || type == Source::Relative;

		if (wide) {
			map = p.map;
		}
	}

	void update(uint64_t now, const Packet &p)
	{
		if (!accept(now, p)) {
			return;
		}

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
		const int dimensions = (xy ? 2 : 0) + (z ? 1 : 0);
		observer.observe(session, outer ? dimensions : 0, past, position, dt, gains, now, wide);
		observer.channel.delay = observer.channel.group ? delay : 0.;
		slot.global = global;
		slot.xy = xy && observer.enabled(0);
		slot.z = z && observer.enabled(2);
		slot.xy_trust = xy_trust;
		slot.z_trust = z_trust;
		slot.map = map;
		observer.stability.copyTo(slot);
	}
};
}
