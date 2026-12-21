#pragma once
#include "DaoInput.hpp"
#include "GyroHistory.hpp"
#include "TrackingDifferentiator.hpp"
namespace kty
{
struct DaoTrack {
	TrackingDifferentiator td{};
	matrix::Vector3d input{};
	uint64_t epoch{}, past{};
	int32_t device{};
	double angle{}, score{-1000.}, hi{10.}, lo{-10.};
	bool reject()
	{
		*this = {};
		return false;
	}
	bool step(const DaoInput &receiver, const GyroHistory &history, const matrix::Quatd &alignment, double dt,
		  double hz, double gain, uint64_t imu_epoch)
	{
		const auto &s = receiver;
		// Configured in FLU cm, body and gyro history already in PX4 FRD.
		const matrix::Vector3d mount_frd{double(s.forward), -double(s.left), -double(s.up)};
		const auto *h = history.lookup(receiver.delay, hz);
		if (!h || !s.available || !s.device || !s.epoch || s.stamp < imu_epoch || h->time_us < imu_epoch ||
		    !(dt > 0. && gain > 0. && dt * gain < 1.)) {
			return reject();
		}
		if (epoch != s.epoch || device != s.device) {
			reject();
		}
		const auto &q = h->rotation;
		const auto pred = (alignment * matrix::Quatd{q(0), q(1), q(2), q(3)}).rotateVector(mount_frd);
		const double horizontal = hypot(pred(0), pred(1)), ref = mount_frd.norm();
		if (!(ref >= 10. && horizontal > 0.5 * ref) || !pred.isAllFinite()) {
			return reject();
		}
		// Positive MAX ENU residual is negative NED yaw.
		input = {(s.north_cm * pred(0) + s.east_cm * pred(1)) / horizontal,
			 (s.north_cm * pred(1) - s.east_cm * pred(0)) / horizontal,
			 matrix::Vector3d{s.north_cm, s.east_cm, s.up_cm}.norm()};
		if (!device) {
			td.value = input;
		} else if (!td.update(input, dt, gain)) {
			return reject();
		}
		device = s.device;
		epoch = s.epoch;
		past = h->time_us;
		const double a = atan2(td.value(1), td.value(0));
		double delta = a - angle;
		if (delta > M_PI) {
			delta -= 2. * M_PI;
		}
		if (delta < -M_PI) {
			delta += 2. * M_PI;
		}
		const double rate = delta * (1. / dt);
		hi += .8 * dt * (rate - hi);
		lo += .8 * dt * (rate - lo);
		if (rate > hi) {
			hi = rate;
		}
		if (rate < lo) {
			lo = rate;
		}
		const double length_error = fabs(td.value(2) - ref);
		const double penalty = length_error < 10. ? length_error / ref / .3 : 1.;
		const double spread = (hi - lo) * (180. / M_PI) * 3.;
		score = 1. - (penalty * penalty + spread * spread);
		angle = a;
		if (!std::isfinite(score)) {
			return reject();
		}
		return true;
	}
};
} // namespace kty
