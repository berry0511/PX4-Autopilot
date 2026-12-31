#pragma once
#include <string.h>

// Persisted in PX4 device IDs and calibration records. Keep stable across upgrades.
#define DRV_GPS_DEVTYPE_N10         0xAE
#define DRV_MAG_DEVTYPE_KTY_N10     0xF3

namespace kty
{
// Driver and startup binding must derive the same five-bit bus from the UART path.
inline int n10SerialBus(const char *port)
{
	const size_t len = strlen(port);
	size_t start = len;

	while (start && port[start - 1] >= '0' && port[start - 1] <= '9') { --start; }

	if (start == len) { return -1; }

	unsigned bus = 0;

	for (size_t i = start; i < len; ++i) {
		bus = bus * 10 + (port[i] - '0');

		if (bus > 31) { return -1; }
	}

	return static_cast<int>(bus);
}
}
