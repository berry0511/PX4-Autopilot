#pragma once
#include "ObserverSection.hpp"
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
	uint32_t gapResets() const { return _gaps; }
	uint32_t joinedPairs() const { return _pairs; }

	void reset()
	{
		_last = 0;
		_residual = {};
	}

	matrix::Vector2<double> update(uint64_t tick, bool flying, const matrix::Vector3d &force,
				      const matrix::Vector3d &axis, uint64_t pair_start = 0, uint64_t split = 0)
	{
		if (!flying || !tick || !force.isAllFinite() || !axis.isAllFinite()) {
			reset();
			return {};
		}

		const matrix::Vector3f direction{axis};

		if (tick == _last) { return {_residual.value(0), _residual.value(1)}; }

		// A validated two-tuple drain is not a sensor gap. Keep the TD state,
		// advance on the newest measurement only. No stale command or catch-up.
		const bool joined = _last && _last == pair_start && split > _last && tick > split
				    && split - _last < 2 * Timing::period_us && tick - split < 2 * Timing::period_us;
		const bool continuous = joined || (_last && tick > _last && tick - _last < 2 * Timing::period_us);
		if (joined) { ++_pairs; }
		if (!continuous && _last) { ++_gaps; }
		const double dt = continuous ? (tick - _last) * 1.e-6 : 1. / Timing::observer_hz;

		if (!continuous) {
			_direction.reset(direction);
			// Control acceleration: two Butterworth sections, distinct pole pairs.
			// Seed all delays with the first measurement, including after a gap.
			for (int k = 0; k < 2; ++k) {
				_force[0][k].lowpass(Timing::observer_hz, 50., k == 0 ? .125 : .375);

				for (int i = 0; i < 3; ++i) {
					if (i != 0) { _force[i][k].copyCoefficients(_force[0][k]); }

					_force[i][k].seed(force(i));
				}
			}

			_residual = {};
		}

		_last = tick;
		const matrix::Vector3d u{_direction.apply(direction)};
		matrix::Vector3d filtered{};

		for (int i = 0; i < 3; ++i) {
			filtered(i) = _force[i][1].apply(_force[i][0].apply(force(i)));
		}

		const double scale = filtered(2) / fmax(.3, u(2));
		const matrix::Vector3d external{filtered(0) - scale * u(0), filtered(1) - scale * u(1), 0.};

		if (!_residual.update(external, dt, 2.)) {
			reset();
			return {};
		}

		return {_residual.value(0), _residual.value(1)};
	}

private:
	uint32_t _gaps{}, _pairs{};
	uint64_t _last{};
	math::LowPassFilter2p<matrix::Vector3f> _direction{Timing::observer_hz, 5.f};
	ObserverSection _force[3][2]{};
	TrackingDifferentiator _residual{};
};
}
