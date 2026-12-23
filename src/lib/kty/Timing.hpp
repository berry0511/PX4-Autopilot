#pragma once

#include <stdint.h>

namespace kty
{
// Periodic ESO and control cadence; sensor integration windows are independent.
struct Timing {
#if defined(CONFIG_ARCH_BOARD_PX4_SITL) || defined(KTY_H743_HITL)
	static constexpr unsigned observer_hz = 250;
	static constexpr unsigned control_divisor = 1;
#else
	static constexpr unsigned observer_hz = 800;
	static constexpr unsigned control_divisor = 2;
#endif
	static constexpr unsigned control_hz = observer_hz / control_divisor;
	static constexpr unsigned period_us = 1000000 / observer_hz;
	static constexpr unsigned pair_age_us = 2 * period_us;
	static constexpr uint64_t progress_limit_us = 3 * period_us * control_divisor + pair_age_us;
	static constexpr double control_dt = 1. / control_hz;
	static_assert(observer_hz % control_divisor == 0 && 1000000 % observer_hz == 0, "integral sample grid");
	static_assert(control_hz % 50 == 0, "50 Hz position lock cadence");
};
}
