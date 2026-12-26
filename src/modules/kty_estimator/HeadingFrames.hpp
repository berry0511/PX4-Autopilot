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

	// NED declination is east-positive. Keep the residual tracker in
	// magnetic axes; rotate only the common navigation frame.
	double declination_deg{};
	double motion_enu{}; // motion-only alignment, radians about Up

	// The native 10-degree table interpolates degrees, not unit vectors.
	// Do not apply a cell that straddles the declination branch cut.
	template<typename Lookup>
	static bool continuousCell(float lat, float lon, Lookup lookup)
	{
		if (!(fabsf(lat) <= 90.f && fabsf(lon) <= 180.f)) { return false; }

		const float y = fminf(80.f, floorf(lat / 10.f) * 10.f);
		const float x = fminf(170.f, floorf(lon / 10.f) * 10.f);
		float lo = 180.f, hi = -180.f;

		for (unsigned corner = 0; corner < 4; ++corner) {
			const float d = lookup(y + ((corner & 2) ? 10.f : 0.f), x + ((corner & 1) ? 10.f : 0.f));
			if (!(fabsf(d) <= 180.f)) { return false; }
			lo = fminf(lo, d);
			hi = fmaxf(hi, d);
		}

		return hi - lo < 180.f;
	}

	void alignNorth(double target_deg, double dt, bool disarmed)
	{
		if (!disarmed || dao_connected || !std::isfinite(target_deg) || fabs(target_deg) > 180.
		    || !(dt > 0. && dt <= .02)) { return; }

		double delta = remainder(target_deg - declination_deg, 360.);

		if (magnetic_seeded) {
			// Late first fix: slew at most one degree per second before arming.
			delta = fmax(-dt, fmin(dt, delta));
		}

		if (fabs(delta) > 1.e-9) {
			declination_deg = remainder(declination_deg + delta, 360.);
			absolute = up(motion_enu - declination_deg * (M_PI / 180.));
		}
	}

	static bool seedStrength(double strength) { return strength >= .3 && strength <= .9; }

	void seedMagnetic(double yaw, double strength)
	{
		if (!initial_scan_done && !magnetic_seeded && !dao_connected) {
			correction = up(-yaw);
			health = seedStrength(strength) ? 50.f : -100.f;
			magnetic_seeded = true;
		}
	}

	static matrix::Quatd up(double a) { return {cos(a * .5), 0., 0., -sin(a * .5)}; }

	// Offline MAX getter snapshot. Timestamps here are 10 MHz ticks, not
	// uORB microseconds. readable includes registration, lock and sample validity.
	struct MagneticRoles {
		uint64_t stamp[3]{};
		unsigned excluded{};

		void read(unsigned slot, uint64_t now, uint64_t update, bool readable, bool slam)
		{
			if (slot >= 3) {
				return;
			}

			if (!readable || (now > update && now - update > 10000000ULL)) {
				stamp[slot] = 0; // +194: retain the last successful role bit.
				return;
			}

			stamp[slot] = update;
			const unsigned bit = 1u << slot;
			excluded = slam ? excluded | bit : excluded & ~bit;
		}
	};

	// Phase 20000 only. Supply aligned, pre-yaw fields in KTY NED axes.
	int scanMagnetic(const MagneticRoles &roles, const matrix::Vector3d (&field)[3], bool fixed)
	{
		if (initial_scan_done) {
			return -1;
		}

		for (int i = 0; i < 3; ++i) {
			if (roles.stamp[i] && !(roles.excluded & (1u << i))) {
				const auto &v = field[i];
				seedMagnetic(fixed ? 0. : atan2(-v(1), v(0)), v.norm());
				initial = i;
				initial_scan_done = true;
				return i;
			}
		}

		initial_scan_done = true;
		return -1;
	}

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
