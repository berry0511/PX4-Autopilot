#pragma once

#if defined(CONFIG_MODULES_KTY_CONTROL)
#include <parameters/param.h>
#include <px4_platform_common/param.h>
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
	int32_t count{};
	return param_get(param_handle(px4::params::CA_ROTOR_COUNT), &count) == PX4_OK && validMotorGroup(motors, count);
}
#endif
}
