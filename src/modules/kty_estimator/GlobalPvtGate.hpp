#pragma once

#include "GlobalErrorObserver.hpp"
#include "PvtLever.hpp"

namespace kty
{
// Offline MS_Position ENU global sv_xy / sv_xyz and position-only s_z.
// One instance per uninterrupted sensor binding. Never use MAX packet age for output authorization.
struct GlobalPvtGate {
	struct Packet {
		bool readable{}, available{}, xyz{};
		uint64_t stamp{};
		double interval{}, delay{}, xy_trust{}, z_trust{}, z_lt_trust{};
		matrix::Vector3d position{}, velocity{};
		PvtInput::Local map{};
	};

	uint64_t stamp{};
	bool outer{}, changed{}, expired{}, xy{}, z{}, global{}, wide{};
	double delay{}, xy_trust{}, z_trust{}, z_lt_trust{};
	matrix::Vector3d position{}, previous_velocity{};
	PvtInput::Local map{};

	enum class Source : uint8_t { Global = 0, Relative = 1, Range = 2 };

private:
	// Snapshot, not a ring pointer: feedback and wrap may change that entry between reports.
	NavigationErrors::Sample delayed{};
	double z_origin{NAN};
	uint64_t delayed_session{};
	int32_t bound_device{};
	uint64_t bound_epoch{}, imu_epoch{};
	bool retired{};

	bool accept(uint64_t now, const Packet &p)
	{
		changed = expired = false;
		outer = p.readable && p.available && p.interval > 0. && p.stamp >= imu_epoch;

		if (!outer) {
			global = false;

		} else if (p.stamp == stamp) {
			// MAX checks age only on a repeated report. Exactly two seconds is retained.
			expired = now > stamp && now - stamp > 2000000ULL;
			outer = !expired;
		}

		if (!outer) {
			xy = z = wide = false;
			position.zero();
			return false;
		}

		if (p.stamp == stamp) {
			return false;
		}

		stamp = p.stamp;
		changed = true;
		delay = p.delay;
		xy_trust = p.xy_trust;
		z_trust = p.z_trust;
		z_lt_trust = p.z_lt_trust;
		return true;
	}

public:
	// IMU restart does not reopen an ended GPS session or change its owner.
	void resetImu(uint64_t sample)
	{
		const int32_t device = bound_device;
		const uint64_t epoch = bound_epoch;
		const uint64_t floor_time = sample > imu_epoch ? sample : imu_epoch;
		const bool closed = retired;
		*this = {};
		bound_device = device;
		bound_epoch = epoch;
		retired = closed;
		imu_epoch = floor_time;
	}

	// +21b0 loads Z directly. No horizontal or velocity observation is implied.
	void updateZ(uint64_t now, const Packet &p, Source type)
	{
		if (!accept(now, p)) {
			return;
		}

		position(2) = p.position(2);
		z = true;
		xy = false;
		global = type == Source::Global;
		wide = global || type == Source::Relative;

		if (wide) {
			map = p.map;
		}
	}

	void update(uint64_t now, const Packet &p)
	{
		if (!accept(now, p)) {
			return;
		}

		map = p.map;

		for (int i = 0; i < (p.xyz ? 3 : 2); ++i) {
			if (!(i == 2 ? z : xy)) {
				position(i) = p.position(i);
				previous_velocity(i) = p.velocity(i);
			}

			position(i) += .5 * p.interval * (p.velocity(i) + previous_velocity(i));
			position(i) += .07 * p.interval * (p.position(i) - position(i));
			previous_velocity(i) = p.velocity(i);
		}

		xy = global = wide = true;
		z = p.xyz;
	}

	// Fixed receiver slot, offline only. Recreate the bank for a different device.
	uint64_t updateReceiver(const PvtInput &input, const PvtLever &arm, GlobalErrorObserver &peer, uint64_t now)
	{
		const bool binding = input.device > 0 && (!bound_device || input.device == bound_device)
				     && input.epoch && input.epoch >= bound_epoch && input.epoch <= now;

		// Retain only the identity watermark across a terminal close.
		// A missed end marker is also covered by the next epoch.
		if (binding && (input.epoch != bound_epoch || (input.closed && !retired))) {
			resetImu(imu_epoch);
			peer = {};
			bound_device = input.device;
			bound_epoch = input.epoch;
			retired = input.closed;
		}

		const auto &r = input.result;
		const auto &local = input.local;
		const auto receipt = input.state.last;
		const bool lever = arm.configured();
		const bool paired = !lever || (arm.ready && arm.device == input.device && arm.epoch == input.epoch
					      && arm.stamp == receipt
					      && arm.gyro_stamp && arm.gyro_stamp >= imu_epoch && arm.gyro_stamp <= receipt);
		Packet packet{};

		if (binding && !retired && receipt >= bound_epoch && receipt == input.receipt && receipt >= stamp
		    && receipt <= now && now - receipt <= 2000000ULL && r.available && local.initialized && paired
		    && input.delay >= 0. && std::isfinite(input.delay)) {
			packet.position = lever ? arm.position : matrix::Vector3d{local.east, local.north, local.up};
			packet.velocity = lever ? arm.velocity : matrix::Vector3d{r.east, r.north, r.up};
			packet.readable = packet.available = packet.position.isAllFinite() && packet.velocity.isAllFinite();
			packet.xyz = r.xyz;
			packet.stamp = receipt;
			packet.interval = local.interval;
			// Ublox passes -1 at update: retain registration delay, not the attitude half-sample target.
			packet.delay = input.delay;
			packet.xy_trust = r.xy;
			packet.z_trust = packet.z_lt_trust = r.z;
			packet.map = local;
		}

		update(now, packet);
		return outer ? bound_epoch : 0;
	}

	// Receiver integration stays in MSL. Offer only relative changes to
	// the local observer, starting on a fresh XYZ report after baro capture.
	void relativeZ(bool ready, double up)
	{
		if (!ready || !z || !outer || !std::isfinite(up)) {
			z = false;
			z_origin = NAN;
		} else if (!std::isfinite(z_origin)) {
			if (changed) {
				z_origin = position(2) - up;
			} else {
				z = false;
			}
		}
	}

	// Call immediately after update/updateZ, before correction and the decimated store.
	void observeDelayed(GlobalErrorObserver &observer, GlobalSelection::Slot &slot, uint64_t session,
			    NavigationErrors &nav, double hz, uint64_t now)
	{
		const bool usable = outer && session && hz > 0. && std::isfinite(hz) && nav.gains.valid();
		const auto newest = nav.history.get_newest().time_us;

		if (!usable || session != delayed_session || newest < delayed.time_us) {
			delayed = {};
			delayed_session = 0;
		}

		if (usable && changed) {
			const auto *past = nav.lookup(delay, hz);
			delayed = past && past->position.isAllFinite() ? *past : NavigationErrors::Sample{};
			delayed_session = session;
		}

		observe(observer, slot, session, delayed.time_us ? &delayed : nullptr,
			delayed.time_us ? 1. / hz : 0., nav.gains, now);
	}

	void observe(GlobalErrorObserver &observer, GlobalSelection::Slot &slot, uint64_t session,
		     const NavigationErrors::Sample *past, double dt, const NavigationErrors::Gains &gains, uint64_t now) const
	{
		const int dimensions = (xy ? 2 : 0) + (z ? 1 : 0);
		auto measurement = position;
		if (z && std::isfinite(z_origin)) { measurement(2) -= z_origin; }
		observer.observe(session, outer ? dimensions : 0, past, measurement, dt, gains, now, wide);
		observer.channel.delay = observer.channel.group ? delay : 0.;
		slot.global = global;
		slot.xy = xy && observer.enabled(0);
		slot.z = z && observer.enabled(2);
		slot.xy_trust = xy_trust;
		slot.z_trust = z_trust;
		slot.map = map;
		observer.stability.copyTo(slot);
	}
};
}
