#pragma once

#include "TrackingDifferentiator.hpp"
#include "PositionHealth.hpp"
#include <cstdint>

namespace kty
{
// MAX ENU velocity-bearing position slots only (sv_xy=16, sv_xyz=18).
// Fixed storage per bound PVT role. Group is a dimension, not a health flag.
struct PositionTrack {
	TrackingDifferentiator td{};
	PositionHealth health{};
	matrix::Vector3d previous{}, acceleration{};
	double delay{};
	uint64_t epoch{}, stamp{}, started{};
	uint8_t count{}, group{};
	bool xyz{};

	void step(uint64_t now, double dt, double gain, uint64_t session, uint64_t receipt, bool vertical,
		  double target, const matrix::Vector3d &velocity)
	{
		if (!session || !receipt || receipt < session || !velocity.isAllFinite() ||
		    !(dt > 0. && gain > 0. && target >= 0.) || !std::isfinite(target)) {
			*this = {};
			return;
		}

		if (session != epoch || vertical != xyz || receipt < stamp || now < started) {
			*this = {};
			epoch = session;
			xyz = vertical;
			started = now;
			stamp = receipt;
			delay = target;
			return;
		}

		delay += (.1 * dt) * (target - delay);
		acceleration.zero();

		if (receipt != stamp) {
			if (count) {
				// Impulse per IMU tick, not a finite difference at GNSS frequency.
				acceleration = (velocity - previous) * (1. / dt);
			}

			previous = velocity;
			stamp = receipt;

			if (count < 3) {
				++count;
				started = now;
				return;
			}
		}

		if (count < 3) {
			return;
		}

		if (!xyz) {
			acceleration(2) = 0.;
		}

		if (!td.update(acceleration, dt, now - started < 3000000ULL ? 3. * gain : gain)) {
			*this = {};
			return;
		}

		group = xyz ? 3 : 2;
	}
};
}
