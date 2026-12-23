#pragma once
#include <lib/kty/Timing.hpp>
#include <lib/mathlib/math/filter/LowPassFilter2p.hpp>
#include "../kty_estimator/TrackingDifferentiator.hpp"

namespace kty
{
// ENU specific force, cm/s². This is total horizontal disturbance,
// not wind velocity. No position feedback or simulated truth input.
class HorizontalDisturbance
{
public:
	void reset()
	{
		_last = 0;
		_residual = {};
	}

	matrix::Vector2<double> update(uint64_t tick, bool flying, const matrix::Vector3d &force,
				      const matrix::Vector3d &axis)
	{
		if (!flying || !tick || !force.isAllFinite() || !axis.isAllFinite()) {
			reset();
			return {};
		}

		const matrix::Vector3f direction{axis};

		if (tick == _last) { return {_residual.value(0), _residual.value(1)}; }

		const bool continuous = _last && tick > _last && tick - _last < 2 * Timing::period_us;
		const double dt = continuous ? (tick - _last) * 1.e-6 : 1. / Timing::observer_hz;

		if (!continuous) {
			_direction.reset(direction);
			_residual = {};
		}

		_last = tick;
		const matrix::Vector3d u{_direction.apply(direction)};
		const double scale = force(2) / fmax(.3, u(2));
		const matrix::Vector3d external{force(0) - scale * u(0), force(1) - scale * u(1), 0.};

		if (!_residual.update(external, dt, 2.)) {
			reset();
			return {};
		}

		return {_residual.value(0), _residual.value(1)};
	}

private:
	uint64_t _last{};
	math::LowPassFilter2p<matrix::Vector3f> _direction{Timing::observer_hz, 5.f};
	TrackingDifferentiator _residual{};
};
}
