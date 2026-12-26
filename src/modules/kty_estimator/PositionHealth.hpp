#pragma once

#include "TiltCorrection.hpp"
#include "DelayedSample.hpp"
#include <cstdint>

namespace kty
{
// Full-rate Acc_Mid is not the half-rate gyro history or the XY derivative history.
class AccMidHistory
{
public:
	void reset() { _count = _next = 0; }

	void push(uint64_t now, const matrix::Vector3d &mid)
	{
		if (_count && (now <= _last || now - _last > 20000)) { reset(); }

		_last = now;
		_stamps[_next] = uint32_t(now);
		_values[_next] = mid;
		_next = (_next + 1u) % capacity;
		if (_count < capacity) { ++_count; }
	}

	matrix::Vector3d read(double delay, bool &covered) const
	{
		const auto slot = [&](unsigned lag) { return (_next + capacity - 1u - lag) % capacity; };
		// 1500 x 20 ms at most. Unsigned modular ages remain valid across wrap.
		const unsigned lag = delayedSample(_count, delay, [&](unsigned n) {
			return uint32_t(_last) - _stamps[slot(n)];
		});
		covered = lag < _count;
		if (covered) { return _values[slot(lag)]; }
		// Preserve MAX saturation only as a score input, never as real coverage.
		if (_count == capacity && std::isfinite(delay) && delay >= 0.) { return _values[_next]; }
		return {};
	}

private:
	static constexpr unsigned capacity = 1500;
	matrix::Vector3d _values[capacity];
	uint64_t _last{};
	uint32_t _stamps[capacity];
	unsigned _next{}, _count{};
};

struct PositionHealth {
	matrix::Vector3d last{}, low{}, high{};
	double minimum{-10.}, maximum{10.}, score{-1000.};
	bool covered{}, mature{};

	static void envelope(double alpha, double value, double &lo, double &hi)
	{
		lo = value < lo ? value : lo + alpha * (value - lo);
		hi = value > hi ? value : hi + alpha * (value - hi);
	}

	void update(const AccMidHistory &history, double delay, const matrix::Vector3d &td, uint64_t age, double dt)
	{
		const double hz = 1. / dt;
		const auto mid = history.read(delay, covered);
		const auto reference = td + matrix::Vector3d{0., 0., 980.665};
		const double a = mid.norm(), b = reference.norm(), difference = a - b;
		const double alpha = .8 * dt;
		score = -1000.;
		mature = age > 7500000ULL;

		if (age < 3000000ULL) {
			minimum = maximum = difference;
			return;
		}

		envelope(alpha, difference, minimum, maximum);

		if (!mature) {
			return;
		}

		const auto error = directionError(mid, reference);
		const auto rate = (error - last) * hz;
		last = error;

		for (int i = 0; i < 3; ++i) {
			envelope(alpha, rate(i), low(i), high(i));
		}

		const double width = std::fabs(maximum - minimum) * .3;
		const double ratio = a > 10. && b > 10. ? difference / fmin(a, b) / .3 : 100.;
		score = 1. - (width * width + ratio * ratio);
	}
};
}
