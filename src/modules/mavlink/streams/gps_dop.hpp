#pragma once

#include <stdint.h>

// MAVLink GPS_RAW_INT / GPS2_RAW: hundredths, UINT16_MAX if unknown.
// Test bounds before casting: NaN and infinity are not integer sentinels.
static inline uint16_t mavlink_gps_dop(float dop)
{
	const float scaled = dop * 100.f;
	return scaled >= .5f && scaled < 65534.5f ? static_cast<uint16_t>(scaled + .5f) : UINT16_MAX;
}
