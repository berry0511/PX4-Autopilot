#pragma once

#if defined(CONFIG_MODULES_KTY_CONTROL)
#include <px4_platform_common/atomic.h>
#endif

namespace kty
{
// Check the configured rotor group, never infer its size from the finite values.
template<typename Motors>
inline bool validMotorGroup(const Motors &motors, int count)
{
	if (count <= 0 || count > Motors::NUM_CONTROLS || !motors.timestamp || motors.timestamp_sample > motors.timestamp) {
		return false;
	}

	for (int i = 0; i < count; ++i) {
		const float minimum = (motors.reversible_flags & (1u << i)) ? -1.f : 0.f;

		if (!(motors.control[i] >= minimum && motors.control[i] <= 1.f)) { return false; }
	}

	return true;
}

#if defined(CONFIG_MODULES_KTY_CONTROL)
// Single controller writer, output providers read only. Do not let an
// uncommitted CA_ROTOR_COUNT change authorize a partial first frame.
inline px4::atomic<int> &confirmedMotorCount()
{
	static px4::atomic<int> count{0};
	return count;
}

template<typename Motors>
inline bool validMotorGroup(const Motors &motors)
{
	return validMotorGroup(motors, confirmedMotorCount().load());
}
#endif
}
