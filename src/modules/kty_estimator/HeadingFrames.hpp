#pragma once
#include "HeadingSelection.hpp"
#include <cstdint>
#include "TrackingDifferentiator.hpp"

namespace kty
{
// Diagnostic heading factors. Both frame factors act on FRD/NED inputs.
// The receiver computes ENU residuals; positive rotation is about Up.
struct HeadingFrames {
	HeadingSelection selection{};
	matrix::Quatd absolute{}, correction{};
	bool dao_connected{};
	bool magnetic_seeded{};
	bool initial_scan_done{}; // MAX leaves the seed phase even when no field is available.
	int initial{-1};
	float health{-100.f}; // Tracking phase only; not a readiness decision.

	void seedMagnetic(double yaw, double strength)
	{
		if (!initial_scan_done && !magnetic_seeded && !dao_connected) {
			correction = up(-yaw);
			health = strength < .3 || strength > .9 ? -100.f : 50.f;
			magnetic_seeded = true;
		}
	}

	static matrix::Quatd up(double a) { return {cos(a * .5), 0., 0., -sin(a * .5)}; }

	// Offline MS_Attitude +25ae..28a4, before step(). The clock is boot
	// time, not IMU epoch age. Never infer ground from a missing report.
	unsigned earlyMagnetic(const HeadingSelection::Source (&sources)[HeadingSelection::count],
			       uint64_t boot_us, bool ground_confirmed, unsigned excluded, bool fixed)
	{
		if (!ground_confirmed || boot_us >= 80000000ULL) {
			return 0;
		}

		unsigned writes = 0;

		for (int i = 0; i < HeadingSelection::first_dao; ++i) {
			if (!(sources[i].score > .5) || (excluded & (1u << i))
			    || (initial >= 0 && (initial <= i || initial >= HeadingSelection::first_dao))) {
				continue;
			}

			// Later slots see the previous selection written by this slot.
			initial = selection.selected;
			absolute = up(fixed ? 0. : selection.offset);
			health = 70.f;
			writes |= 1u << i;
		}

		return writes;
	}

	double step(const HeadingSelection::Source (&sources)[5], double dt, bool fixed, const bool (&slam)[2],
		    double (&mag_previous)[3], TrackingDifferentiator *const (&dao)[2], unsigned stamps)
	{
		const int prior = selection.selected;
		const double delta = selection.update(sources, dt);
		const int id = selection.selected;
		if (id < 0) {
			if (std::isfinite(dt) && dt > 0.) {
				health = static_cast<float>(static_cast<double>(health) - .15 * dt);
				health = health < -100.f ? -100.f : health;
			}

			return 0.;
		}
		if (id >= 3 && id != prior && !dao_connected && !slam[id - 3]) {
			absolute = up(fixed ? 0. : selection.offset);
			dao_connected = true;
			initial = id;
			health = 70.f;
		}
		correction = up(delta) * correction;
		correction.normalize();
		for (int i = 0; i < 3; i++) {
			if (stamps & (1u << i)) {
				mag_previous[i] -= delta;
			}
		}
		const double c = cos(delta), s = sin(delta);
		for (int i = 0; i < 2; i++) {
			if (stamps & (8u << i)) {
				auto &v = dao[i]->value;
				const double x = v(0), y = v(1);
				v(0) = c * x + s * y;
				v(1) = c * y - s * x;
			}
		}
		return delta;
	}
	matrix::Quatd attitude(const matrix::Quatd &integral) const
	{
		auto q = absolute * correction * integral;
		q.normalize();
		return q;
	}
};
} // namespace kty
