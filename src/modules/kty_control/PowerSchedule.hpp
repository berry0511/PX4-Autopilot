#pragma once

#include <cmath>
#include <cstdint>

namespace kty
{
// ACTUAL bus voltage, not OCV, remaining capacity or PX4's battery scale.
// A battery is bound before arming. Never silently bind a new source in flight.
struct PowerSchedule {
	uint64_t stamp{}, last{};
	unsigned key{};
	uint32_t barometer{};
	uint8_t calibration{};
	uint64_t hold_until{};

	void baroEpoch(uint64_t now, uint32_t device, uint8_t generation)
	{
		if (device != barometer || calibration != generation) {
			barometer = device;
			calibration = generation;
			// Drain in-flight receipts and the pending fit across a change.
			hold_until = now + 50000;
		}
	}
	float volts{}, factor{1.f};
	bool valid{}, density_valid{}, unsettled{};

	void battery(uint64_t now, uint64_t time, unsigned identity, bool armed, float raw)
	{
		if (!time || time > now || now - time > 600000 || !identity
		    || !(raw > 0.f && std::isfinite(raw)) || (armed && identity != key)) {
			valid = false;
			return;
		}

		if (identity != key) {
			key = identity;
			stamp = 0;
		}

		if (time <= stamp) {
			if (time < stamp) { valid = false; }
			return;
		}

		if (!valid || !stamp || time - stamp > 600000) {
			volts = raw;
		} else {
			volts += .1f * float(time - stamp) * 1.e-6f * (raw - volts);
		}

		stamp = time;
		valid = true;
	}

	void update(uint64_t now, bool armed, float reference, float pressure, float temperature)
	{
		valid = valid && now >= stamp && now - stamp <= 600000;
		if (!armed && !valid) { key = 0; }

		const bool enabled = reference > 7.f;
		const bool voltage_ok = valid && volts > 7.f;
		const float voltage = enabled && voltage_ok ? fminf(3.f, fmaxf(.35f, volts / reference)) : 1.f;
		const float kelvin = temperature + 273.15f;
		const bool measured = kelvin > 100.f && std::isfinite(kelvin) && pressure > 0.f && std::isfinite(pressure);
		const float relative = measured ? pressure / (287.26f * kelvin * 1.225f) : 0.f;
		density_valid = relative > 0.f && 1.f / relative > .7f;
		const float target = voltage * (density_valid ? relative : 1.f);
		// Bound post-arm transitions (including stale data -> neutral).
		const float step = now > last ? fminf(.05f, float(now - last) * 1.e-6f) : 0.f;
		factor = armed ? fminf(factor + step, fmaxf(factor - step, target)) : target;
		unsettled = now < hold_until || (enabled && !voltage_ok) || !density_valid || fabsf(factor - target) > 1.e-5f;
		last = now;
	}
};
}
