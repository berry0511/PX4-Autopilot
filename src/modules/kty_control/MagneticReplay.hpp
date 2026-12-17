#pragma once

#include "ObserverSection.hpp"
#include "../kty_estimator/HeadingFrames.hpp"

namespace kty
{
// Offline MAX inputs only. The LP bank sees sensor-frame samples; TD4
// sees a freshly rotated field on every successful getter, even on holds.
struct MagneticReplay {
	struct Slot {
		ObserverSection lp[3][2]{};
		matrix::Vector3d filtered{};
		TrackingDifferentiator td{};

		void acquire(double period, const matrix::Vector3d &raw, const matrix::Vector3d &rotated)
		{
			const double hz = 1. / period;
			ObserverSection poles[2]{};

			if (hz > 19.9) {
				poles[0].lowpass(hz, 10., .125);
				poles[1].lowpass(hz, 10., .375);
			}

			for (int i = 0; i < 3; ++i) {
				for (int j = 0; j < 2; ++j) {
					lp[i][j] = poles[j];
					lp[i][j].subtract(-raw(i)); // seed all four delays
				}
			}

			filtered = raw;
			td = {};
			td.value = rotated;
		}
	};

	HeadingFrames::MagneticRoles roles{};
	Slot slots[3]{};

	bool update(unsigned i, uint64_t now, uint64_t stamp, bool readable, bool slam, double period,
		    double dt, double gain, const matrix::Vector3d &raw, const matrix::Vector3d &rotated)
	{
		if (i >= 3) {
			return false;
		}

		const uint64_t prior = roles.stamp[i];
		roles.read(i, now, stamp, readable, slam);

		if (!roles.stamp[i]) {
			return false;
		}

		if (!raw.isAllFinite() || !rotated.isAllFinite() || !(period > 0.) || !std::isfinite(period)
		    || !(dt > 0. && gain > 0. && dt * gain < 1.)) {
			roles.stamp[i] = 0;
			return false;
		}

		auto &s = slots[i];

		if (!prior) {
			s.acquire(period, raw, rotated);
			return true;
		}

		if (prior != stamp) {
			for (int j = 0; j < 3; ++j) {
				s.filtered(j) = s.lp[j][1].apply(s.lp[j][0].apply(raw(j)));
			}
		}

		if (!s.filtered.isAllFinite() || !s.td.update(rotated, dt, gain)) {
			roles.stamp[i] = 0;
			return false;
		}

		return true;
	}
};
}
