#pragma once

#include <matrix/math.hpp>
#include <cstdint>
#include <cmath>

namespace kty
{
// Single work queue owner. PX4 TimestampedRingBuffer has 8-bit indices;
// both DAO slots need non-destructive reads from the same 1500 entries.
class GyroHistory
{
public:
	struct Entry {
		uint64_t time_us;
		matrix::Quatf rotation;
	};

	void reset()
	{
		_next = 0;
		_count = 0;
		_half = false;
	}

	// One call per accepted KTY gyro integral, before tilt alignment.
	void push(uint64_t sample, const matrix::Quatf &rotation)
	{
		_half = !_half;

		if (_half) {
			return;
		}

		_entries[_next] = {sample, rotation};
		_next = (_next + 1u) % capacity;

		if (_count < capacity) {
			++_count;
		}
	}

	// MAX indexes relative to the last write, not the current frame.
	// Do not expose unfilled entries or pass saturation off as full coverage.
	const Entry *lookup(double delay_s, double gyro_hz) const
	{
		if (!std::isfinite(delay_s) || !std::isfinite(gyro_hz) || gyro_hz <= 0.) {
			return nullptr;
		}

		const double lag = delay_s > 0. ? delay_s * gyro_hz * 0.5 : 0.;

		if (!(lag < _count)) {
			return nullptr;
		}

		const unsigned index = (_next + capacity - 1u - static_cast<unsigned>(lag)) % capacity;
		return &_entries[index];
	}

private:
	static constexpr unsigned capacity = 1500;
	Entry _entries[capacity];
	unsigned _next{};
	unsigned _count{};
	bool _half{};
};
}
