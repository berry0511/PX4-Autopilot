#pragma once

#include "QuadAllocation.hpp"
#include <uORB/topics/actuator_motors.h>

namespace kty
{
// PX4 4001 order shared by x500 and the H743 Quad X. Caller owns publication and arming gates.
inline bool x500Shadow(const QuadAllocation &allocation, uint64_t sample, uint64_t now, actuator_motors_s &frame)
{
	frame = {};

	for (float &value : frame.control) {
		value = NAN;
	}

	if (!sample || now < sample || now - sample > 2500) {
		return false;
	}

	for (double value : allocation.rotor) {
		if (!(value >= 10. && value <= 100.)) {
			return false;
		}
	}

	// FLU: MAX FL, RL, RR, FR -> logical FR, RL, FL, RR.
	// Map the MAX idle floor to the configured ESC minimum, not a second idle offset.
	constexpr int order[]{3, 1, 0, 2};

	for (int i = 0; i < 4; ++i) {
		frame.control[i] = static_cast<float>((allocation.rotor[order[i]] - 10.) / 90.);
	}

	frame.timestamp_sample = sample;
	frame.timestamp = now;
	return true;
}
}
