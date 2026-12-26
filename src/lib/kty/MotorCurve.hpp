#pragma once

namespace kty
{
// Both arming supervision and the output gate must recognize the
// same single forward-only four-motor allocation, before curve mapping.
template<typename Motors>
inline bool validMotorGroup(const Motors &motors)
{
	if (motors.reversible_flags || !motors.timestamp || motors.timestamp_sample > motors.timestamp) {
		return false;
	}

	for (int i = 0; i < 4; ++i) {
		if (!(motors.control[i] >= 0.f && motors.control[i] <= 1.f)) { return false; }
	}

	return true;
}

// A non-negative reference nonlinearity requires f >= 1 - m.
// In particular, a legacy linear inverse must use the full interval.
constexpr bool validMotorCurve(float factor, float full)
{
	return full >= .6f && full <= 1.f && factor >= 0.f && factor <= 1.f && factor + full >= 1.f;
}
}
