#pragma once

#include <cmath>
#include "ReplayMath.hpp"
#include "../kty_estimator/HeadingFrames.hpp"

namespace kty
{
// Offline MAX inputs only. The LP bank sees sensor-frame samples; TD4
// sees a freshly rotated field on every successful getter, even on holds.
struct MagneticReplay {
	// MS_AttitudeHeading +0x664..0x7a4. Keep the fused magnetic recurrence
	// local: reassociating the shared control filter changes its rounding.
	struct Pole {
		double b{}, a1{}, a2{}, x1{}, x2{}, y1{}, y2{};

		void lowpass(double hz, double cutoff, double fraction)
		{
			const double w = tan(M_PI / (hz / cutoff));
			const double pole = 2. * cos(M_PI * fraction);
			const double scale = 1. / (::fma(w, pole, 1.) + w * w);
			b = w * w * scale;
			a1 = 2. * (w * w - 1.) * scale;
			a2 = (::fma(w, -pole, 1.) + w * w) * scale;
		}

		void seed(double value)
		{
			x1 = x2 = y1 = y2 = value;
		}

		double apply(double x)
		{
			if (!(b > 0.)) {
				seed(x);
				return x;
			}

			const double sum = ::fma(2., x1, x) + x2;
			const double y = ::fma(-a2, y2, ::fma(b, sum, -a1 * y1));
			x2 = x1;
			y2 = y1;
			x1 = x;
			y1 = y;
			return y;
		}
	};

	// MAX sensor axes only. PX4 vehicle_magnetometer is already in FRD.
	struct Mount {
		matrix::Quatd rotation{};
		bool valid{};

		bool configure(float roll_deg, float pitch_deg, const matrix::Quatf &level)
		{
			valid = false;
			matrix::Quatd calibration{level(0), level(1), level(2), level(3)};

			if (!std::isfinite(roll_deg) || !std::isfinite(pitch_deg)
			    || !calibration.isAllFinite() || !(calibration.norm_squared() > 0.)) {
				return false;
			}

			// MS_Main_Gyro converts the float parameters before widening.
			const double x = -roll_deg * 0.0174532925f;
			const double y = -pitch_deg * 0.0174532925f;
			const double angle = sqrt(x * x + y * y);
			matrix::Quatd tilt{};

			if (.5 * angle >= 2.220446049250313e-16) {
				const double scale = sin(.5 * angle) / angle;
				tilt = matrix::Quatd{cos(.5 * angle), x * scale, y * scale, 0.};
			}

			calibration.normalize();
			rotation = tilt * calibration;
			rotation.normalize();
			valid = rotation.isAllFinite();
			return valid;
		}
	};

	// Sensors.cpp assigns the internal magnetometer to role 2. A
	// missing external calibration must not reuse a previous transform.
	bool observeMounted(unsigned i, uint64_t now, uint64_t stamp, bool readable, bool slam, double period,
			    double dt, double gain, const matrix::Vector3d &raw, const matrix::Quatd &gyro,
			    const Mount &mount)
	{
		const bool external = i != 2;
		const bool usable = readable && (!external || mount.valid);
		return observe(i, now, stamp, usable, slam, period, dt, gain, raw,
			       external && usable ? gyro * mount.rotation : gyro);
	}

	struct Slot {
		Pole lp[3][2]{};
		matrix::Vector3d filtered{};
		TrackingDifferentiator td{};
		matrix::Vector3d point{}, offset{};
		bool have_point{}, advanced{};

		// Match the Y, X, Z accumulation order at +2cee and +2d10.
		static double squared(const matrix::Vector3d &v)
		{
			return ::fma(v(2), v(2), ::fma(v(0), v(0), v(1) * v(1)));
		}

		void learn()
		{
			if (!have_point) {
				point = filtered;
				have_point = true;
				return;
			}

			const auto current = filtered - offset;
			const auto previous = point - offset;
			const auto change = current - previous;
			const double distance = squared(change);

			if (distance > .1 * .1) {
				auto correction = change * (.5 * (squared(current) - squared(previous)) / distance);
				const double power = squared(correction);

				if (power > .0004) {
					correction *= sqrt(.0004 / power);
				}

				if (correction.isAllFinite()) {
					offset += correction * .05;
					point = filtered;
				}
			}
		}

		void acquire(double period, const matrix::Vector3d &raw, const matrix::Vector3d &rotated)
		{
			const double hz = 1. / period;
			Pole poles[2]{};

			if (hz > 19.9) {
				poles[0].lowpass(hz, 10., .125);
				poles[1].lowpass(hz, 10., .375);
			}

			for (int i = 0; i < 3; ++i) {
				for (int j = 0; j < 2; ++j) {
					lp[i][j] = poles[j];
					lp[i][j].seed(raw(i)); // seed all four delays
				}
			}

			filtered = raw;
			td = {};
			td.value = rotated;
		}
	};

	HeadingFrames::MagneticRoles roles{};
	Slot slots[3]{};

	// Rotate after subtracting the saved sensor-frame offset. LP input
	// remains uncompensated by this learner.
	bool observe(unsigned i, uint64_t now, uint64_t stamp, bool readable, bool slam, double period,
		     double dt, double gain, const matrix::Vector3d &raw, const matrix::Quatd &rotation)
	{
		return i < 3 && update(i, now, stamp, readable, slam, period, dt, gain, raw,
				       rotation.rotateVector(raw - slots[i].offset));
	}

	// Call once after arbitration in the tracking phase (+2c78). An
	// interrupted stream loses its comparison point, not its offset.
	void finishHeading()
	{
		for (unsigned i = 0; i < 3; ++i) {
			auto &s = slots[i];

			if (!roles.stamp[i]) {
				s.have_point = false;

			} else if (s.advanced) {
				s.learn();
			}

			s.advanced = false;
		}
	}

	template<bool Ordered = false>
	bool update(unsigned i, uint64_t now, uint64_t stamp, bool readable, bool slam, double period,
		    double dt, double gain, const matrix::Vector3d &raw, const matrix::Vector3d &rotated)
	{
		if (i >= 3) {
			return false;
		}

		slots[i].advanced = false;
		const uint64_t prior = roles.stamp[i];
		roles.read(i, now, stamp, readable, slam);

		if (!roles.stamp[i]) {
			return false;
		}

		if (!raw.isAllFinite() || !rotated.isAllFinite() || !(period > 0.) || !std::isfinite(period)
		    || !(dt > 0. && gain > 0. && dt * gain < 1.)) {
			roles.stamp[i] = 0;
			return false;
		}

		auto &s = slots[i];

		if (!prior) {
			s.acquire(period, raw, rotated);
			return true;
		}

		if (prior != stamp) {
			s.advanced = true;

			for (int j = 0; j < 3; ++j) {
				s.filtered(j) = s.lp[j][1].apply(s.lp[j][0].apply(raw(j)));
			}
		}

		if (!s.filtered.isAllFinite() ||
		    !(Ordered ? replay::advance(s.td, rotated, dt, gain) : s.td.update(rotated, dt, gain))) {
			roles.stamp[i] = 0;
			return false;
		}

		return true;
	}
};
}
