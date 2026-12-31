#pragma once
#include <lib/kty/Timing.hpp>
#include <stdint.h>
#include <cmath>
namespace kty
{
struct PvtInput {
	// Transport guard only. A stale or unpaired allocation cannot relax the receiver threshold.
	static bool freshFlight(uint64_t sample, uint64_t published, uint64_t epoch, uint64_t last_imu, uint64_t now)
	{
		return epoch && sample >= epoch && sample <= last_imu && last_imu <= now
		       && sample <= published && published <= now && now - sample <= Timing::pair_age_us;
	}

	struct Result {
		bool available, xyz, precise;
		uint8_t fix;
		double lat, lon, alt, east, north, up, xy, z;
	};
	// One state per uninterrupted receiver session. Local receipt time only.
	struct Receiver {
		uint64_t last{}, start{};
		bool seeded{}, stable{}, valid{}, vertical{}, precise{};
		double alt{}, prev{};
		template <class Packet> Result sample(const Packet &p, uint64_t now, bool mobile, bool flight, bool m10 = false)
		{
			uint8_t fix = p.fix_type ? p.fix_type : 1;
			if (p.fix_type && (p.flags & 3) == 3) {
				if ((p.flags >> 6) == 1) {
					fix = 5;
				}
				if ((p.flags >> 6) == 2) {
					fix = 6;
				}
			}
			const bool good = p.fix_type == 3 && (p.flags & 1) && p.num_sv >= 5;
			if (!good || (valid && p.h_acc_mm > (!mobile && flight ? 15000U : 3500U))) {
				valid = vertical = stable = false;
			} else if (!valid) {
				if (p.h_acc_mm >= 2500) {
					stable = false;
				} else if (!stable) {
					start = now;
					stable = true;
				} else if (now - start > 3000000) {
					valid = true;
					stable = false;
				}
			}
			// Retain XY while retiring only the unusable vertical channel.
			// Never integrate an invalid velocity or seed from an invalid MSL.
			const bool z_data = p.v_acc_mm && p.v_acc_mm != UINT32_MAX
					    && p.altitude_msl_mm != INT32_MIN && p.velocity_ned_mm_s[2] != INT32_MIN;

			if (!z_data) {
				vertical = seeded = precise = false;
				alt = prev = 0.;
			}

			const double msl = z_data ? p.altitude_msl_mm * .1 : 0.;
			if (z_data && !vertical && p.v_acc_mm < 2500) {
				vertical = seeded = true;
				alt = msl;
			}
			if (p.v_acc_mm > 15000) {
				vertical = false;
			}
			// MAX TIME() starts at zero; integration is capped even on the first sample.
			const double dt = now - last > 1000000 ? 1. : (now - last) * 1e-6;
			last = now;
			const double up = z_data ? -double(p.velocity_ned_mm_s[2]) * .1 : 0.;
			if (seeded) {
				alt += .5 * (up + prev) * dt;
			}
			prev = up;
			const bool entering = z_data && !mobile && !precise && fix == 6 && p.v_acc_mm < 250;
			precise = entering || (!mobile && precise && fix == 6 && p.v_acc_mm <= 350);
			if (entering) {
				alt = msl;
			}
			if (precise) {
				alt += .5 * dt * (msl - alt);
			}
			const double h = p.h_acc_mm * .1, v = p.v_acc_mm * .1;
			const double min_h = (mobile || m10) ? 150. : (fix == 6 ? 0. : 100.);
			const double min_v = mobile ? 300. : (precise ? 0. : (m10 ? 150. : 200.));
			return {valid, vertical && !entering,	    precise,
				fix,   p.latitude_e7 * 1e-7,	    p.longitude_e7 * 1e-7,
				alt,   p.velocity_ned_mm_s[1] * .1, p.velocity_ned_mm_s[0] * .1,
				up,    h < min_h ? min_h : h,	    v < min_v ? min_v : v};
		}
	};
	// Zero lever arm only. Local XY in centimetres, Z is absolute MSL-based altitude.
	struct Local {
		bool initialized{};
		double lat0{}, lon0{}, east{}, north{}, up{};
		double interval{-1.};
		uint64_t changed{};

		void update(const Result &r, uint64_t stamp, uint64_t previous, bool was_available)
		{
			interval = (stamp - previous) * 1.e-6;

			if (was_available != r.available) {
				changed = stamp;
			}

			if (!r.available) {
				return;
			}

			constexpr double radius_cm = 637139300.;
			constexpr double radians = 0.01745329251994329576923690768489;
			const double lat = r.lat * radians;
			const double lon = r.lon * radians;

			if (!initialized) {
				lat0 = lat;
				lon0 = lon;
				initialized = true;
			}

			double delta = lon - lon0;

			if (delta > M_PI) {
				delta -= 2. * M_PI;

			} else if (delta < -M_PI) {
				delta += 2. * M_PI;
			}

			east = delta * radius_cm * std::cos(lat);
			north = (lat - lat0) * radius_cm;
			up = r.alt;
		}
	};

	int32_t device{};
	// MAX receiver registration default, not an inferred N10 clock offset.
	double delay{0.1f};
	Local local{};

	// Simulated receivers have no modeled receiver lag. Only a local
	// sample timestamp can measure the time spent before publication.
	// HIL_GPS.time_usec is on the simulator clock, never board HRT.
	static double simulationDelay(uint64_t sample, uint64_t publication)
	{
		if (!publication || sample > publication) { return NAN; }

		return sample ? double(publication - sample) * 1.e-6 : 0.;
	}

	double targetDelay() const { return delay + 0.5 * local.interval; }
	uint64_t epoch{}, receipt{}, local_sample{};

	// Only a sample stamped in this flight computer's time domain can
	// shorten the receipt deadline. Receiver model delay is not a clock.
	bool fresh(uint64_t now) const
	{
		const uint64_t start = local_sample ? local_sample : receipt;
		return start && start <= receipt && receipt <= now && now - start <= 250000;
	}

	bool closed{};
	Result result{};
	Receiver state{};
	void resetTracking()
	{
		local = {};
		state = {};
		result = {};
	}
	void expire(uint64_t now)
	{
		if (state.last && (now < state.last || now - state.last > 2000000ULL)) {
			resetTracking();
		}
	}
	template <class Packet>
	void observe(const Packet &p, uint64_t now, uint64_t imu_epoch, bool mobile, bool flight, uint64_t sample = 0, bool m10 = false)
	{
		if (device <= 0 || p.device_id != static_cast<uint32_t>(device) || !p.receiver_epoch ||
		    p.receiver_epoch < epoch || p.timestamp < p.receiver_epoch || p.timestamp > now) {
			return;
		}
		if (p.receiver_epoch > epoch) {
			resetTracking();
			epoch = p.receiver_epoch;
			receipt = 0;
			closed = false;
		}
		if (closed || p.timestamp < receipt) {
			return;
		}
		if (!p.has_pvt) {
			closed = true;
			resetTracking();
			return;
		}
		if (p.timestamp == receipt || p.timestamp < imu_epoch || now - p.timestamp > 2000000ULL) {
			return;
		}
		const uint64_t previous_sample = local_sample ? local_sample : state.last;
		receipt = p.timestamp;
		local_sample = sample;
		expire(receipt);
		const auto previous = state.last ? state.last : epoch;
		const bool was_available = result.available;

		if (!state.last) {
			local.changed = epoch;
		}

		// N10 marks rejected wire observations with fix_type=0. Never seed
		// or integrate their altitude or velocity, even with a small vAcc.
		if (!p.fix_type) {
			resetTracking();
			return;
		}

		// Reject malformed coordinates before initializing a map.
		if (p.latitude_e7 < -900000000 || p.latitude_e7 > 900000000 ||
		    p.longitude_e7 < -1800000000 || p.longitude_e7 > 1800000000) {
			resetTracking();
			return;
		}

		// A brief outage can invalidate the PX4 solution while MAX still
		// retains its receiver. Do not feed an inconsistent first fix into
		// the position observer. Use the normal receiver reacquisition gate.
		// Changes in publication delay can hide a gap between samples.
		// Retain the receipt check as well. Only board-local timestamps
		// are used here; a receipt-only receiver keeps its original clock.
		const uint64_t current_sample = sample ? sample : receipt;
		const uint64_t observation_dt = current_sample > previous_sample ?
					       current_sample - previous_sample : receipt - previous;

		if (was_available && local.initialized && (receipt - previous > 250000 || observation_dt > 250000)) {
			const double dt = double(observation_dt) * 1.e-6;
			Local next = local;
			Result candidate{};
			candidate.available = true;
			candidate.lat = p.latitude_e7 * 1.e-7;
			candidate.lon = p.longitude_e7 * 1.e-7;
			next.update(candidate, receipt, previous, true);
			const double dn = next.north - local.north - .5 * dt * (result.north + p.velocity_ned_mm_s[0] * .1);
			const double de = next.east - local.east - .5 * dt * (result.east + p.velocity_ned_mm_s[1] * .1);

			if (hypot(dn, de) > result.xy + p.h_acc_mm * .1) {
				state.valid = state.stable = false;
				result.available = false;
				local.changed = receipt;
				return;
			}
		}

		result = state.sample(p, receipt, mobile, flight, m10);
		local.update(result, receipt, previous, was_available);
	}
};
} // namespace kty
