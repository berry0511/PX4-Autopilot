#pragma once
#include "../kty_estimator/DaoTrack.hpp"

#include "MagneticReplay.hpp"
#include "PositionReplay.hpp"

namespace kty
{
// Offline tracking phase. The caller owns the gyro ring, the joint
// correction and an immutable sine grid. No estimator output subscriptions.
struct HeadingReplay {
	using Q = matrix::Quatd;
	using Vec = matrix::Vector3d;
	HeadingFrames frames{};
	Q absolute_enu{};
	MagneticReplay magnetic{};
	// MagneticInputs::Slot also owns calibrated uORB data. Raw replay
	// needs just the envelope, with the two fused squares retained.
	struct Field {
		double last_angle{}, last_strength{.6}, score{-1000.};
		double low{-10.}, high{10.};

		void updateScore(double angle, double strength, double dt)
		{
			const double diff = angle - last_angle;
			const double delta = diff > M_PI || diff < -M_PI ? matrix::wrap_pi(diff) : diff;
			const double frequency = 1. / dt;
			const double rate = delta * frequency;
			const double alpha = .8 * dt;
			low = rate < low ? rate : ::fma(alpha, rate - low, low);
			high = rate > high ? rate : ::fma(alpha, rate - high, high);
			const double spread = (high - low) * (180. / M_PI) * 5.;
			const double change = (strength - last_strength) * frequency * 20.;
			const double penalty = strength < .2 || strength > 1.2 ? 1. : 0.;
			score = 1. - ::fma(change, change, ::fma(spread, spread, penalty));
			last_angle = angle;
			last_strength = strength;
		}
	};
	Field fields[3]{};
	// DaoTrack::reject clears only the observation. MAX keeps the role
	// byte across loss and overwrites it on the next acquisition.
	struct Receiver : DaoTrack {
		bool slam{}, reported{};
	};
	Receiver tracks[2]{};
	bool dao_fixed{}; // isDAOSensorFixed(), not the first-connection latch.
	HeadingSelection::Source sources[5]{};

	static bool mount(MagneticReplay::Mount &out, float roll, float pitch, const matrix::Quatf &level,
			  const replay::Grid &grid)
	{
		out.valid = false;
		if (!std::isfinite(roll) || !std::isfinite(pitch) || !level.isAllFinite() ||
		    !(level.norm_squared() > 0.f)) {
			return false;
		}
		const auto tilt = replay::increment(Vec{-roll * 0.0174532925f, -pitch * 0.0174532925f, 0.}, grid);
		out.rotation = replay::product(tilt, replay::unit(level(0), level(1), level(2), level(3)));
		out.valid = out.rotation.isAllFinite();
		return out.valid;
	}

	bool sample(unsigned i, uint64_t now, uint64_t stamp, bool readable, bool slam, double period, double dt,
		    double gain, const Vec &raw, const Q &gyro_flu, const MagneticReplay::Mount &installation)
	{
		if (i >= 3) {
			return false;
		}
		const bool valid = readable && (i == 2 || installation.valid);
		const auto q = i != 2 && valid ? replay::product(gyro_flu, installation.rotation) : gyro_flu;
		return magnetic.update<true>(i, now, stamp, valid, slam, period, dt, gain, raw,
					     replay::transform(q, raw - magnetic.slots[i].offset));
	}

	// Single calibrated PX4 field, no second installation rotation. Call once
	// after each accepted IMU sample, including warm-up (+253c, not just +2cc4).
	// A missing field invalidates the slot, not the accepted IMU prediction.
	bool sampleCalibrated(uint64_t now_us, uint64_t stamp_us, double period, double dt, double gain,
			      const Vec &field_frd, const AttitudeReplay &imu)
	{
		const auto &u = imu.integral;
		const Q gyro_flu{u(0), u(1), -u(2), -u(3)};
		MagneticReplay::Mount identity{};
		identity.valid = true;
		const bool valid = imu.initialized && stamp_us && stamp_us <= now_us && now_us <= UINT64_MAX / 10;
		return sample(0, now_us * 10, stamp_us * 10, valid, false, period, dt, gain,
			      AttitudeReplay::flu(field_frd), gyro_flu, identity);
	}

	// The delayed integral is FRD. Preserve both basis changes and the
	// intervening normalization, even for a purely horizontal antenna.
	static Q sensorFrame(const Q &joint, const matrix::Quatf &gyro)
	{
		constexpr double r = .7071067811865475244;
		const double w = r * (joint(0) + joint(3)), x = r * (joint(1) + joint(2));
		const double y = r * (joint(1) - joint(2)), z = r * (joint(0) - joint(3));
		const Q align{-r * x - r * y, r * w + r * z, r * w - r * z, r * y - r * x};
		const Q delayed{gyro(0), gyro(1), gyro(2), gyro(3)};
		return replay::product(replay::product(align, delayed), Q{0., 1., 0., 0.});
	}

	// Prevent reciprocal folding across the two separately rounded divisions.
	static double divide(double a, double b)
	{
		volatile double denominator = b;
		volatile double quotient = a / denominator;
		return quotient;
	}

	// +0x1006 VMLA rounds the product before addition. Comparing
	// hypot instead can reject a squared projection just above the limit.
	static bool horizontal(double east, double north, double length)
	{
		volatile double east2 = east * east;
		volatile double north2 = north * north;
		const double half = .5 * length;
		return north2 + east2 > half * half;
	}

	static bool observeDao(Receiver &s, const DaoInput &rx, const GyroHistory &history, const Q &joint, double dt,
			       double hz, double gain, uint64_t epoch, const replay::Grid &grid, bool slam = false,
			       const MagneticReplay::Mount *raw_mount = nullptr)
	{
		s.reported = rx.available;
		const auto *past = history.lookup(rx.delay, hz);
		if (!past || !rx.available || !rx.configured() || !rx.epoch || rx.stamp < epoch ||
		    past->time_us < epoch || !(dt > 0. && gain > 0. && dt * gain < 1.)) {
			return s.reject();
		}
		if (s.epoch != rx.epoch || s.device != rx.device) {
			s.reject();
		}

		const Vec base{rx.forward, rx.left, rx.up};
		const double ref = sqrt(replay::dot(base, base));
		Q frame;
		if (raw_mount) {
			// Raw MAX baseline only. Convert the delayed FRD integral
			// to FLU before applying MS_OFFSET * AirframeCalib.
			if (!raw_mount->valid) {
				return s.reject();
			}
			const auto &q = past->rotation;
			const Q flu{q(0), q(1), -q(2), -q(3)};
			frame = replay::product(replay::product(joint, flu), raw_mount->rotation);

		} else {
			frame = sensorFrame(joint, past->rotation);
		}

		const auto v = replay::transform(frame, base);
		if (!v.isAllFinite() || !horizontal(v(0), v(1), ref)) {
			return s.reject();
		}
		double sn, cs;
		replay::circle(atan2(v(1), v(0)), grid, sn, cs);
		const Vec obs{rx.east_cm, rx.north_cm, rx.up_cm};
		s.input = {::fma(obs(0), cs, obs(1) * sn), ::fma(-obs(0), sn, obs(1) * cs),
			   sqrt(replay::dot(obs, obs))};
		if (!s.input.isAllFinite()) {
			return s.reject();
		}
		if (!s.device) {
			s.slam = slam;
			s.td.value = s.input;
		} else if (!replay::advance(s.td, s.input, dt, gain)) {
			return s.reject();
		}
		s.device = rx.device;
		s.epoch = rx.epoch;
		s.past = past->time_us;

		const double a = atan2(s.td.value(1), s.td.value(0));
		double diff = a - s.angle;
		if (diff > M_PI) {
			diff -= 2. * M_PI;
		}
		if (diff < -M_PI) {
			diff += 2. * M_PI;
		}
		const double rate = diff * (1. / dt);
		s.hi = ::fma(.8 * dt, rate - s.hi, s.hi);
		s.lo = ::fma(.8 * dt, rate - s.lo, s.lo);
		if (rate > s.hi) {
			s.hi = rate;
		}
		if (rate < s.lo) {
			s.lo = rate;
		}
		const double error = fabs(s.td.value(2) - ref);
		const double penalty = error < 10. ? divide(divide(error, ref), .3) : 1.;
		const double spread = (s.hi - s.lo) * (180. / M_PI) * 3.;
		s.score = 1. - ::fma(spread, spread, penalty * penalty);
		s.angle = a;
		if (!std::isfinite(s.score)) {
			return s.reject();
		}
		return true;
	}

	// Supply all three getter results first. Rotate only the horizontal
	// value, never the higher TD derivatives or the baseline length.
	double step(const Q &joint, double dt, const replay::Grid &grid)
	{
		if (!(dt > 0.) || !std::isfinite(dt) || !joint.isAllFinite()) {
			return 0.;
		}
		return track(joint, dt, grid, false, 0, false);
	}

	// Run before PositionReplay::update. The aligned tick scans once;
	// it does not arbitrate, rotate DAO values or learn magnetic offsets.
	bool referenceStep(const PositionReplay &position, const Q &joint, double dt, const replay::Grid &grid,
			   uint64_t boot_us, bool ground_confirmed, double &delta)
	{
		using Phase = PositionReplay::Phase;
		if (!position.reference_clock || !(dt > 0.) || !std::isfinite(dt) || !joint.isAllFinite()
		    || position.phase == Phase::warming || position.phase == Phase::transfer || position.phase == Phase::inactive) {
			return false;
		}

		if (position.phase == Phase::aligned) {
			if (frames.initial_scan_done) {
				return false;
			}

			Vec ned[3]{};
			for (int j = 0; j < 3; ++j) {
				const auto v = replay::transform(joint, magnetic.slots[j].td.value);
				ned[j] = {v(1), -v(0), -v(2)};
			}
			const int id = frames.scanMagnetic(magnetic.roles, ned, position.ins_fixed);
			delta = id < 0 || position.ins_fixed ? 0. : atan2(-ned[id](1), ned[id](0));
			return true;
		}

		if (!frames.initial_scan_done) {
			return false;
		}

		delta = track(joint, dt, grid, position.ins_fixed, boot_us, ground_confirmed);
		return true;
	}

private:
	double track(const Q &joint, double dt, const replay::Grid &grid, bool fixed, uint64_t boot_us,
		     bool ground_confirmed)
	{
		unsigned mask = 0;
		double last[3]{};
		for (int j = 0; j < 3; j++) {
			auto &s = fields[j];
			if (!magnetic.roles.stamp[j]) {
				s = {};
				sources[j] = {};
				continue;
			}
			const auto v = replay::transform(joint, magnetic.slots[j].td.value);
			s.updateScore(atan2(v(0), v(1)), sqrt(replay::dot(v, v)), dt);
			sources[j] = {s.score, s.last_angle};
			last[j] = s.last_angle;
			mask |= 1u << j;
		}
		for (int j = 0; j < 2; j++) {
			auto &s = tracks[j];
			sources[3 + j] =
			    s.device ? HeadingSelection::Source{s.score, s.angle} : HeadingSelection::Source{};
		}
		// +140e clears only when neither getter reported availability.
		// +28c8 sets on a positive DAO candidate, including SLAM.
		if (!tracks[0].reported && !tracks[1].reported) {
			dao_fixed = false;
		}
		if (sources[3].score > 0. || sources[4].score > 0.) {
			dao_fixed = true;
		}
		const bool slam[2]{tracks[0].slam, tracks[1].slam};
		TrackingDifferentiator *unused[2]{};
		const unsigned writes = frames.earlyMagnetic(sources, boot_us, ground_confirmed,
							    magnetic.roles.excluded, fixed);
		if (writes) {
			// Early alignment consumes the previous offset, before arbitration.
			absolute_enu = replay::increment(Vec{0., 0., fixed ? 0. : frames.selection.offset}, grid);
		}
		const bool connected = frames.dao_connected;
		const double delta = frames.step(sources, dt, fixed, slam, last, unused, mask);
		if (!connected && frames.dao_connected) {
			absolute_enu = replay::increment(Vec{0., 0., fixed ? 0. : frames.selection.offset}, grid);
		}

		for (int j = 0; j < 3; j++) {
			fields[j].last_angle = last[j];
		}
		if (frames.selection.selected >= 0) {
			const auto dq = replay::increment(Vec{0., 0., delta}, grid);
			for (auto &s : tracks) {
				if (s.device) {
					const auto v = replay::transform(dq, s.td.value, true);
					s.td.value(0) = v(0);
					s.td.value(1) = v(1);
				}
			}
		}
		magnetic.finishHeading();
		return delta;
	}
};
} // namespace kty
