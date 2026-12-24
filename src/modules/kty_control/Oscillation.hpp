#pragma once

#include <cmath>
#include <cstdint>

namespace kty
{
// Six completed alternating lobes. Compare peak-to-peak excursions over
// three periods; a step, decay or isolated spike is not sustained growth.
struct Oscillation {
	struct Train {
		uint64_t edge{}, detected{};
		float peak{}, amplitude[6]{};
		int sign{};
		unsigned count{}, period{};

		void push(uint64_t t, float value, float floor)
		{
			if (!std::isfinite(value) || (edge && (t <= edge || t - edge > 120000))) {
				*this = {};
				return;
			}

			if (fabsf(value) < floor) { return; }

			const int next = value > 0.f ? 1 : -1;
			if (next == sign) {
				peak = fmaxf(peak, fabsf(value));
				return;
			}

			const auto span = t - edge;
			if (sign && span >= 28000 && span <= 110000) {
				for (int i = 0; i < 5; ++i) { amplitude[i] = amplitude[i + 1]; }
				amplitude[5] = peak;
				period = (period * 3 + unsigned(span)) / 4;
				if (!count) { period = unsigned(span); }
				if (count < 6) { ++count; }

				const float a = amplitude[0] + amplitude[1];
				const float b = amplitude[2] + amplitude[3];
				const float c = amplitude[4] + amplitude[5];
				if (count == 6 && b > 1.2f * a && c > 1.2f * b && c > 2.f * a && c > 12.f * floor) {
					detected = t;
				}
			} else {
				count = 0;
				detected = 0;
			}

			edge = t;
			sign = next;
			peak = fabsf(value);
		}
	};

	Train rate{}, request{};
	uint64_t previous{};

	bool update(uint64_t t, float gyro_rad_s, float differential)
	{
		if (previous && (t <= previous || t - previous > 12000)) { *this = {}; }
		previous = t;
		rate.push(t, gyro_rad_s, .04f);
		request.push(t, differential, .4f);
		return rate.detected && request.detected && t - rate.detected < 110000 && t - request.detected < 110000
		       && rate.period * 4 < request.period * 5 && request.period * 4 < rate.period * 5;
	}
};
}
