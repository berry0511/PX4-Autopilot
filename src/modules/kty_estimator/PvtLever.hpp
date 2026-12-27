#pragma once

#include "GyroHistory.hpp"
#include "PvtInput.hpp"

namespace kty
{
// Physical antenna offset from IMU, not the DAO baseline. Separate diagnostic
// state: never feed compensated data back into the receiver's height integrator.
struct PvtLever {
	// The timestamp is from receiver ingress. Delivery can straddle a gyro
	// tick. Never apply an alignment newer than the packet to its lever arm.
	struct PriorAlignment {
		uint64_t sample{};
		matrix::Quatd rotation{};

		static bool canStore(uint64_t qualified, uint64_t latest, uint64_t epoch, bool blocked)
		{
			return !blocked && qualified && qualified == latest && latest >= epoch;
		}

		bool usable(uint64_t receipt, uint64_t latest, bool gap) const
		{
			// The owner retains only the preceding qualified alignment and
			// clears it on an IMU discontinuity. Use receipt order, not
			// another independent time limit on adjacent alignments.
			return !gap && sample && sample <= receipt && receipt < latest;
		}
	};

	float forward{}, left{}, up{};
	int32_t device{};
	uint64_t epoch{}, stamp{}, gyro_stamp{};
	matrix::Vector3d offset{}, position{}, velocity{};
	bool ready{};

	bool configured() const { return std::fabs(forward) > 0.f || std::fabs(left) > 0.f || std::fabs(up) > 0.f; }

	void clear()
	{
		device = 0;
		epoch = stamp = gyro_stamp = 0;
		ready = false;
	}

	static matrix::Vector3d rotate(const matrix::Quatd &attitude, const matrix::Vector3d &arm_frd)
	{
		const auto ned = attitude.rotateVector(arm_frd);
		return {ned(1), ned(0), -ned(2)};
	}

	static matrix::Vector3d compensate(const matrix::Vector3d &v, const matrix::Vector3d &change, double dt)
	{
		return dt > .0001 ? v - change * (1. / dt) : v;
	}

	void update(const PvtInput &p, const GyroHistory &history, const matrix::Quatd &alignment,
		    uint64_t aligned_at, bool gap)
	{
		const auto time = p.state.last;

		if (!time || time < aligned_at || !aligned_at) {
			clear();
			return;
		}

		// -1 selects the most recent half-rate write. Never use a newer IMU sample.
		const auto *h = history.latest();

		if (h && h->time_us > time) {
			h = history.atReceipt(time, 0.);
		}

		if (!h) {
			clear();
			return;
		}

		const auto &q = h->rotation;
		auto attitude = alignment * matrix::Quatd{q(0), q(1), q(2), q(3)};
		attitude.normalize();
		const auto next = rotate(attitude, {double(forward), -double(left), -double(up)});

		if (!next.isAllFinite()) {
			clear();
			return;
		}

		// Driver registration can precede KTY startup. Seed from a real observation.
		ready = !gap && stamp && device == p.device && epoch == p.epoch && time > stamp && time - stamp <= 2000000ULL
			&& p.result.available;

		if (ready) {
			position = matrix::Vector3d{p.local.east, p.local.north, p.local.up} - next;
			velocity = compensate({p.result.east, p.result.north, p.result.up}, next - offset, p.local.interval);
		}

		offset = next;
		stamp = time;
		gyro_stamp = h->time_us;
		device = p.device;
		epoch = p.epoch;
	}
};
}
