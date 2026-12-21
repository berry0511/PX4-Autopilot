#pragma once

#include "PvtInput.hpp"
#include <matrix/math.hpp>

namespace kty
{
// One coherent MAX getter snapshot. These are not the navigation correction or heading winners.
struct GlobalSelection {
	static constexpr unsigned count = 16;

	struct Slot {
		bool global{}, xy{}, z{};
		matrix::Vector3d lt_health{NAN, NAN, NAN};
		double xy_trust{NAN}, z_trust{NAN};
		PvtInput::Local map{};
		matrix::Vector3d offset{NAN, NAN, NAN}; // Position_Infs, not sensor minus current estimate
	};

	struct Winner {
		int index{-1};
		double score{99999999.};

		void consider(unsigned i, double cost)
		{
			if (std::isfinite(cost) && cost < score) {
				index = static_cast<int>(i);
				score = cost;
			}
		}
	};

	Winner xy{}, z{}, xyz{};
	PvtInput::Local xy_map{}, xyz_map{};
	matrix::Vector2<double> xy_offset{NAN, NAN}, xyz_offset{NAN, NAN};
	double z_offset{NAN};

	static GlobalSelection select(const Slot (&slots)[count])
	{
		GlobalSelection result{};

		for (unsigned i = 0; i < count; ++i) {
			const auto &s = slots[i];

			if (!s.global) {
				continue;
			}

			const auto &h = s.lt_health;
			const double horizontal = s.xy ? sqrt(h(0) * h(0) + h(1) * h(1)) + s.xy_trust : static_cast<double>(NAN);
			const double vertical = s.z ? h(2) + s.z_trust : static_cast<double>(NAN);
			result.xy.consider(i, horizontal);
			result.z.consider(i, vertical);

			if (s.xy && s.z) {
				result.xyz.consider(i, sqrt(vertical * vertical + horizontal * horizontal));
			}
		}

		if (result.xy.index >= 0) {
			const auto &s = slots[result.xy.index];
			result.xy_map = s.map;
			result.xy_offset = {s.offset(0), s.offset(1)};
		}

		if (result.xyz.index >= 0) {
			const auto &s = slots[result.xyz.index];
			result.xyz_map = s.map;
			result.xyz_offset = {s.offset(0), s.offset(1)};
		}

		if (result.z.index >= 0) {
			result.z_offset = slots[result.z.index].offset(2);
		}

		return result;
	}
};
}
