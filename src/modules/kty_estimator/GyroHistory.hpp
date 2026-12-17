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

	const Entry *latest() const { return _count ? &_entries[(_next + capacity - 1u) % capacity] : nullptr; }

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

	// MAX get_history_AttitudeQuat: current factors, delayed integral. Caller supplies
	// both factors in the integral's basis. Never overwrite the fallback on failure.
	bool attitude(double delay_s, double gyro_hz, const matrix::Quatd &heading,
		      const matrix::Quatd &correction, matrix::Quatd &result) const
	{
		const auto *entry = lookup(delay_s, gyro_hz);

		if (!entry) {
			return false;
		}

		auto frame = heading * correction;
		const double norm = frame.norm();

		if (!(norm > 0.) || !std::isfinite(norm)) {
			return false;
		}

		frame /= norm;
		const auto &q = entry->rotation;
		auto rotated = frame * matrix::Quatd{q(0), q(1), q(2), q(3)};
		const double length = rotated.norm();

		if (!(length > 0.) || !std::isfinite(length)) {
			return false;
		}

		rotated /= length;
		result = rotated;
		return true;
	}

	// Find the last sample not later than
	// receipt minus receiver delay. Never extrapolate across ring boundaries.
	const Entry *atReceipt(uint64_t receipt, double delay_s) const
	{
		const double us = delay_s * 1.e6;

		if (!_count || !(us >= 0. && us < static_cast<double>(receipt))) {
			return nullptr;
		}

		const uint64_t target = receipt - static_cast<uint64_t>(us + .5);
		const unsigned start = (_next + capacity - _count) % capacity;

		if (target > _entries[(_next + capacity - 1) % capacity].time_us) {
			return nullptr;
		}

		unsigned low = 0;
		unsigned high = _count;

		while (low < high) {
			const unsigned mid = (low + high) / 2;

			if (_entries[(start + mid) % capacity].time_us <= target) {
				low = mid + 1;
			} else {
				high = mid;
			}
		}

		return low ? &_entries[(start + low - 1) % capacity] : nullptr;
	}

private:
	static constexpr unsigned capacity = 1500;
	Entry _entries[capacity];
	unsigned _next{};
	unsigned _count{};
	bool _half{};
};
}
