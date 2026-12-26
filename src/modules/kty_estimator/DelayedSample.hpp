#pragma once

#include <cmath>
#include <cstdint>

namespace kty
{
// Full-rate histories advance once per IMU packet, not once per accelerometer
// integration period. Age is measured from the newest entry in microseconds.
// Return count on missing coverage. Do not consume samples or extrapolate.
template<typename Age>
unsigned delayedSample(unsigned count, double delay, Age age)
{
	if (!count || !(delay >= 0.) || !std::isfinite(delay)) { return count; }

	const double target = delay * 1.e6;
	if (target > age(count - 1) + .5) { return count; }

	unsigned lo = 0, hi = count - 1;

	while (lo < hi) {
		const unsigned mid = lo + (hi - lo) / 2;
		if (age(mid) < target) {
			lo = mid + 1;

		} else {
			hi = mid;
		}
	}

	if (!lo) { return lo; }

	const auto older = age(lo);
	const auto newer = age(lo - 1);
	if (older <= newer || older - newer > 20000) { return count; }

	return target - newer <= older - target ? lo - 1 : lo;
}
}
