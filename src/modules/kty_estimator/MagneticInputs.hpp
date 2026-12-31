#pragma once

#include "HeadingFrames.hpp"
#include "GyroHistory.hpp"
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/vehicle_magnetometer.h>

namespace kty
{
// Native PX4 publications contain calibrated FRD fields, not MAX role IDs.
struct MagneticInputs {
	struct Slot {
		vehicle_magnetometer_s sample{};
		TrackingDifferentiator tracker{};
		matrix::Vector3d measured{};
		double last_angle{}, last_strength{.6}, score{-1000.};
		double strength_rate{};
		uint64_t score_timestamp_sample{}, pending_stamp{}; // history miss on this update only
		double low{-10.}, high{10.};
		bool initialized{}, stale{};

		void updateScore(double angle, double strength, double dt)
		{
			const double diff = angle - last_angle;
			const double delta = diff > M_PI || diff < -M_PI ? matrix::wrap_pi(diff) : diff;
			const double frequency = 1. / dt;
			const double rate = delta * frequency;
			const double alpha = .8 * dt;
			low = rate < low ? rate : low + alpha * (rate - low);
			high = rate > high ? rate : high + alpha * (rate - high);
			const double spread = (high - low) * (180. / M_PI) * 5.;
			const double change = (strength - last_strength) * frequency * 20.;
			strength_rate = change / 20.;
			score_timestamp_sample = sample.timestamp_sample;
			const double penalty = strength < .2 || strength > 1.2 ? 1. : 0.;
			score = 1. - (penalty + spread * spread + change * change);
			last_angle = angle;
			last_strength = strength;
		}

		void update(const vehicle_magnetometer_s *next, const matrix::Quatd &relative, double dt, double gain,
			    const GyroHistory *history = nullptr)
		{
			pending_stamp = 0;

			if (!next || !matrix::Vector3f{next->magnetometer_ga}.isAllFinite()) {
				if (sample.timestamp_sample) {
					*this = {};
				}

				return;
			}

			const bool changed = sample.device_id != next->device_id
					     || sample.calibration_count != next->calibration_count;
			if (changed) { *this = {}; }

			// A held FRD observation belongs to one orientation, not every
			// subsequent gyro tick. Hold the vector in the inertial frame.
			if (sample.timestamp_sample != next->timestamp_sample) {
				matrix::Quatd past{};
				// The half-rate history may still be one write behind.
				// Retry this report without renewing the previous measurement.
				if (history && !history->magneticRotation(next->timestamp_sample, past)) {
					pending_stamp = next->timestamp_sample;
					// Only propagate a previously accepted, still-fresh vector.
					// Never advance the measurement stamp while waiting for history.
					if (sample.timestamp_sample && !stale && !tracker.update(measured, dt, gain)) {
						*this = {};
					}
					return;
				}

				const auto &m = next->magnetometer_ga;
				const matrix::Vector3d body{m[0], m[1], m[2]};
				measured = history ? past.rotateVector(body) : relative.rotateVector(body);
				if (changed) { tracker.value = measured; }
				sample = *next;
			}

			if (!tracker.update(measured, dt, gain)) {
				*this = {};
			}
		}
	};

	// KTY cold start only. Never promote a score or re-align a published solution.
	// MAX scans once, so defer a bad scan instead of latching a failed seed.
	struct Startup {
		enum Reason { Ready, NoField, Strength, Authority, Changed, Settling, Tilt };
		bool waiting{}, armed_once{}, alternate{};
		uint64_t first{}, last{};
		uint32_t device{};
		int index{-1};
		uint8_t calibration{};
		matrix::Vector3d direction{};
		double raw{}, filtered{};

		// A steep field can rotate 90 degrees in yaw with very little
		// change in its 3-D direction. Compare the actual seed plane too.
		static bool aligned(const matrix::Vector3d &a, const matrix::Vector3d &b, double cosine)
		{
			const double length = hypot(a(0), a(1)) * hypot(b(0), b(1));
			return length > 0. && a(0) * b(0) + a(1) * b(1) >= cosine * length;
		}

		Reason wait(Reason reason)
		{
			waiting = true;
			first = last = 0;
			return reason;
		}

		// Ground proof for restarts, prior arming and alternate seed selection.
		// The current arming epoch must be clear; historical reasons may remain.
		static bool grounded(uint64_t now, const vehicle_status_s &status, const actuator_armed_s &arm,
				     const vehicle_land_detected_s &land)
		{
			return status.timestamp && status.timestamp <= now && now - status.timestamp <= 1000000
			       && status.arming_state == vehicle_status_s::ARMING_STATE_DISARMED && !status.armed_time
			       && arm.timestamp && arm.timestamp <= now && now - arm.timestamp <= 1250000
			       && !arm.armed && !arm.armed_time && !arm.termination && !arm.kill && !arm.in_esc_calibration_mode
			       && land.timestamp && land.timestamp <= now && now - land.timestamp <= 1250000
			       && land.landed && land.at_rest && !land.freefall;
		}

		void noteArming(const vehicle_status_s &status)
		{
			armed_once |= status.arming_state == vehicle_status_s::ARMING_STATE_ARMED || status.armed_time
				      || status.latest_arming_reason || status.latest_disarming_reason;
		}

		Reason check(const Slot (&slots)[3], const matrix::Quatd &alignment, [[maybe_unused]] const matrix::Quatd &integral,
			     uint64_t now, const vehicle_status_s &status, bool tilt, bool ground = false, bool scanned = false)
		{
			raw = filtered = 0.;
			noteArming(status);

			if (!tilt) { return wait(Tilt); }

			if ((armed_once || alternate) && !ground) { return wait(Authority); }

			int i = 0;

			while (i < 3 && !slots[i].sample.timestamp_sample) {
				++i;
			}

			if (i == 3) { return wait(NoField); }

			// Do not switch back to a newly recovered lower slot during dwell.
			if (last && index >= 0) { i = index; }

			const Reason reason = qualify(slots, i, alignment, now, status);

			if (reason == Ready || reason == Settling || reason == Authority || !ground || scanned) {
				return reason;
			}

			// A failed candidate has already reset the dwell. Never splice
			// samples or the direction reference across devices.
			const double failed_raw = raw;
			const double failed_filtered = filtered;

			for (int j = 0; j < 3; ++j) {
				if (j == i || !slots[j].sample.timestamp_sample) { continue; }

				const Reason next = qualify(slots, j, alignment, now, status);

				if (next == Settling || next == Ready) {
					alternate = true;
					return next;
				}
			}

			raw = failed_raw;
			filtered = failed_filtered;
			return reason;
		}

		Reason qualify(const Slot (&slots)[3], int i, const matrix::Quatd &alignment, uint64_t now,
			       const vehicle_status_s &status)
		{
			const auto &s = slots[i].sample;
			const auto stamp = s.timestamp_sample;
			const auto field = alignment.rotateVector(slots[i].tracker.value);
			const auto input = alignment.rotateVector(slots[i].measured);
			raw = input.norm();
			filtered = field.norm();

			if (!stamp || slots[i].stale || !s.device_id || stamp > now || now - stamp > 250000 || !(hypot(field(0), field(1)) > 1.e-6)
			    || !(hypot(input(0), input(1)) > 1.e-6)) {
				return wait(NoField);
			}

			if (!HeadingFrames::seedStrength(raw) || !HeadingFrames::seedStrength(filtered)) {
				return wait(Strength);
			}

			if (status.arming_state != vehicle_status_s::ARMING_STATE_DISARMED || status.armed_time
			    || !status.timestamp || status.timestamp > now || now - status.timestamp > 1000000) {
				return wait(Authority);
			}

			if (last && (device != s.device_id || calibration != s.calibration_count || index != i
				     || stamp < last || stamp - last > 250000)) {
				return wait(Changed);
			}

			if (!first) {
				// A cached pre-interruption sample may not backdate the
				// start of uninterrupted authority. Only new samples advance it.
				first = waiting ? now : stamp;
				device = s.device_id;
				calibration = s.calibration_count;
				index = i;
				direction = input / raw;
			}

			// Duplicates never advance the dwell. In the gyro-relative frame a
			// recovered field must stay within 10 degrees of the first direction.
			constexpr double cos3 = .998629535;
			constexpr double cos5 = .996194698;

			if (!aligned(input, field, cos3) || !aligned(direction, input, cos5) || !aligned(direction, field, cos5)
			    || (waiting && (direction.dot(input) < .984807753 * raw || direction.dot(field) < .984807753 * filtered))) {
				return wait(Changed);
			}

			last = stamp;
			return waiting && (stamp < first || stamp - first < 1000000) ? Settling : Ready;
		}
	};

	int32_t ids[3]{}; // Explicit roles, never overwritten by automatic selection.
	uint32_t automatic[3]{};
	// Bit i blocks an explicitly bound but uncalibrated/disabled role.
	unsigned blocked{};
	uint64_t rejected_through[3]{};
	Slot slots[3]{};
	vehicle_magnetometer_s reports[4]{};

	bool configured() const { return ids[0] || ids[1] || ids[2]; }

	bool valid(bool primary_only) const
	{
		int count = 0;

		for (int i = 0; i < 3; ++i) {
			if (ids[i] < 0) {
				return false;
			}

			if (ids[i]) {
				++count;

				for (int j = 0; j < i; ++j) {
					if (ids[i] == ids[j]) {
						return false;
					}
				}
			}
		}

		return !primary_only || count <= 1;
	}

	void reset()
	{
		for (auto &slot : slots) {
			slot = {};
		}

		for (auto &report : reports) {
			report = {};
		}
	}

	void update(const matrix::Quatd &relative, uint64_t now, double dt, double gain, const GyroHistory *history = nullptr)
	{
		for (auto &r : reports) {
			if (!r.timestamp_sample || r.timestamp_sample > now || now - r.timestamp_sample > 2000000ULL) {
				r = {};
			}
		}

		for (int i = 0; i < 3; ++i) {
			vehicle_magnetometer_s *match = nullptr;

			if (blocked & (1u << i)) {
				rejected_through[i] = now;
				slots[i] = {};
				continue;
			}

			const uint32_t id = configured() ? static_cast<uint32_t>(ids[i]) : automatic[i];

			if (id) {
				for (auto &r : reports) {
					if (r.device_id == id) {
						if (match) {
							rejected_through[i] = now;
							match = nullptr; // Ambiguous ownership during instance changes.
							break;
						}

						match = &r;
					}
				}

			}

			// A disappearing contender cannot rehabilitate a held observation.
			if (match && match->timestamp_sample <= rejected_through[i]) { match = nullptr; }

			const auto &old = slots[i].sample;

			if (match && match->device_id == old.device_id && match->timestamp_sample < old.timestamp_sample) {
				*match = {}; // Do not re-seed from a rejected cached report on the next tick.
				match = nullptr;
			}

			// Freeze short gaps; never score or select an expired sample.
			// Preserve the original two-second history budget for reacquisition.
			if (match && now - match->timestamp_sample > 250000) {
				slots[i].pending_stamp = 0;
				slots[i].stale = true;
				continue;
			}

			slots[i].stale = old.timestamp_sample && (old.timestamp_sample > now || now - old.timestamp_sample > 250000);
			slots[i].update(match, relative, dt, gain, history);
			// Pending history cannot renew the age of a held observation.
			const auto held = slots[i].sample.timestamp_sample;
			slots[i].stale = held && (held > now || now - held > 250000);
		}
	}
};
}
