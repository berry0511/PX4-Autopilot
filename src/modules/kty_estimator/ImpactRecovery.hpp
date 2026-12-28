#pragma once

#include <stdint.h>
#include <cmath>

namespace kty
{
// A missing impulse is not evidence of landing. Compare two independently
// timed fixes against the *moving* prediction. Units are ENU cm/s.
struct ImpactRecovery {
	struct Fix {
		uint64_t time{}, epoch{};
		int32_t device{};
		double up{};
	};

	uint64_t cut{}, arm{}, first{};
	Fix before{};
	double residual{};

	void start(uint64_t t, uint64_t armed, Fix fix, double predicted)
	{
		*this = {};
		if (armed && armed < t && fix.device && fix.epoch && fix.epoch <= fix.time
		    && fix.time >= armed && fix.time < t && t - fix.time <= 100000
		    && predicted < -200. && fabs(predicted - fix.up) <= 100.) {
			cut = t;
			arm = armed;
			before = fix;
		}
	}

	bool observe(uint64_t t, uint64_t armed, Fix fix, double &predicted)
	{
		if (!cut) { return false; }

		if (armed != arm || fix.device != before.device || fix.epoch != before.epoch
		    || t <= cut || t - cut > 250000 || !fix.time || fix.time < before.time
		    || !std::isfinite(fix.up) || !std::isfinite(predicted)) {
			*this = {};
			return false;
		}

		// Exclude the shared endpoint and queued pre-impact measurements.
		if (fix.time <= cut || fix.time > t || fix.time == first) { return false; }

		const double error = fix.up - predicted;
		// At least four times the maximum admitted speed uncertainty.
		if (t - fix.time > 12000 || error < 200. || error > 2. * fabs(before.up) + 100.
		    || (first && (fix.time < first || fix.time - first > 100000 || fabs(error - residual) > 50.))) {
			*this = {};
			return false;
		}

		if (!first) {
			first = fix.time;
			residual = error;
			return false;
		}

		if (fix.time - first < 20000) { return false; }

		predicted += .5 * (error + residual);
		*this = {};
		return true;
	}
};
}
