#pragma once
#include <cmath>
#include <cstdint>

namespace kty
{
struct DaoInput {
	int32_t device{};
	float forward{}, left{}, up{}, delay{};
	uint64_t epoch{}, receipt{}, pvt{}, good{}, stamp{};
	double east_cm{}, north_cm{}, up_cm{};
	bool closed{}, available{};

	bool configured() const
	{
		const double x = forward, y = left, z = up;
		const double length2 = x * x + y * y + z * z;
		return device > 0 && std::isfinite(length2) && length2 >= 100. && std::isfinite(delay) &&
		       delay >= 0.f;
	}

	// Retain the session watermark even after invalidation.
	void expire(uint64_t now)
	{
		if (stamp && (now < stamp || now - stamp > 1500000ULL))
			available = false;
		if (pvt && (now < pvt || now - pvt > 2000000ULL)) {
			available = false;
			stamp = good = pvt = 0;
		}
	}

	template <typename Snapshot> void observe(const Snapshot &s, uint64_t now, uint64_t imu_epoch)
	{
		if (!configured() || s.device_id != static_cast<uint32_t>(device) || !s.receiver_epoch ||
		    s.receiver_epoch < epoch || s.timestamp < s.receiver_epoch || s.timestamp > now)
			return;
		if (s.receiver_epoch > epoch) {
			epoch = s.receiver_epoch;
			closed = available = false;
			stamp = receipt = pvt = good = 0;
		}
		if (closed || s.timestamp < receipt)
			return;
		if (!s.has_relative) {
			closed = true;
			available = false;
			stamp = pvt = good = 0;
			return;
		}
		const uint64_t heartbeat = s.latest_pvt_timestamp;

		if (heartbeat > now || heartbeat < s.pvt_timestamp || (heartbeat && heartbeat < epoch)) {
			return;
		}

		if (s.timestamp == receipt || s.timestamp < imu_epoch) {
			if (heartbeat > pvt) {
				pvt = heartbeat;
			}

			expire(now);
			return;
		}

		receipt = s.timestamp;
		expire(receipt);
		if (s.pvt_timestamp < epoch || s.pvt_timestamp > receipt || s.pvt_timestamp < pvt ||
		    receipt - s.pvt_timestamp > 2000000ULL)
			return;
		pvt = heartbeat;
		const float n = s.accuracy_ne[0] * 0.01f, e = s.accuracy_ne[1] * 0.01f;
		const bool valid = s.pvt_fix_type >= 1 && s.pvt_fix_type <= 5 && (s.pvt_flags & 0xc3) == 0x83 &&
				   static_cast<double>(n * n + e * e) < 7.7 * 7.7;
		// Invalid packets must not refresh the last usable baseline.
		if (valid || !good || receipt - good > 2000000ULL) {
			if (valid)
				good = receipt;
			stamp = receipt;
			east_cm = s.position_cm[1];
			north_cm = s.position_cm[0];
			up_cm = -static_cast<double>(s.position_cm[2]);
			available = valid;
		}
		expire(now);
	}
};
} // namespace kty
