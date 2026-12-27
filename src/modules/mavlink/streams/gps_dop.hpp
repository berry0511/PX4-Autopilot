#pragma once

#include <stdint.h>

// MAVLink GPS_RAW_INT / GPS2_RAW: hundredths, UINT16_MAX if unknown.
// Test bounds before casting: NaN and infinity are not integer sentinels.
static inline uint16_t mavlink_gps_dop(float dop)
{
	const float scaled = dop * 100.f;
	// HIL_GPS supplies zero when no DOP is available. Do not round positive values.
	return scaled > 0.f && scaled < UINT16_MAX ? static_cast<uint16_t>(scaled) : UINT16_MAX;
}
