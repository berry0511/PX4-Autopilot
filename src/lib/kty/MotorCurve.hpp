#pragma once

#if defined(CONFIG_MODULES_KTY_CONTROL)
#include <uORB/topics/kty_allocation_geometry.h>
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
template<typename Motors>
inline bool validMotorGroup(const Motors &motors)
{
	// Only one 6 x 4 applied geometry is currently supported. Never
	// substitute pending CA_ROTOR_COUNT writes for an applied layout.
	// Variable layouts need a count correlated with the motor sample.
	constexpr int count = sizeof(kty_allocation_geometry_s::effectiveness) / sizeof(float) / 6;
	return validMotorGroup(motors, count);
}
#endif
}
