#pragma once

#include "InertialPrediction.hpp"
#include "PvtInput.hpp"
#include "TrackingDifferentiator.hpp"
#include <lib/ringbuffer/TimestampedRingBuffer.hpp>

namespace kty
{
// MS_Position 0x4030–4110, 0x65fc–6688: read before each tenth write.
struct NavigationErrors {
	// MS_OFFSET slots 8..15. Startup snapshot survives receiver and prediction resets.
	struct Gains {
		float xy_pos_fil{7.f}, z_pos_fil{7.f}, xy_vel_fil{7.f}, z_vel_fil{7.f};
		float z_s{.5f}, z_v{.5f}, xy_s{1.5f}, xy_v{3.f};

		bool valid() const
		{
			const auto pole = [](float p) { return p >= .1f && p <= 9.f; };
			const auto gain = [](float p) { return p >= 0.f && p <= 5.f; };
			return pole(xy_pos_fil) && pole(z_pos_fil) && pole(xy_vel_fil) && pole(z_vel_fil)
			       && gain(z_s) && gain(z_v) && gain(xy_s) && gain(xy_v);
		}
	};

	Gains gains{};

	struct Sample {
		uint64_t time_us{};
		matrix::Vector3d position{}, velocity{};
	};

	struct Channel {
		TrackingDifferentiator position{}, velocity{};
		matrix::Vector3d previous{};
		uint64_t epoch{}, history_time{};
		int group{};
		double delay{};

		void observe(uint64_t session, int dimensions, const Sample *past, const matrix::Vector3d &measurement,
			     double dt, const Gains &cfg)
		{
			if (!session || !past || (dimensions != 2 && dimensions != 3) || !measurement.isAllFinite()) {
				*this = {};
				return;
			}

			auto error = measurement - past->position;

			if (dimensions == 2) {
				error(2) = 0.;
			}

			if (epoch != session || group != dimensions) {
				*this = {};
				epoch = session;
				group = dimensions;
				position.value = previous = error;
			}

			// MS_Main.cpp slots 8–11 all default to 7. Difference at IMU rate, not PVT rate.
			if (!position.updateAxes(error, dt, cfg.xy_pos_fil, cfg.z_pos_fil)
			    || !velocity.updateAxes((error - previous) * (1. / dt), dt, cfg.xy_vel_fil, cfg.z_vel_fil)) {
				*this = {};
				return;
			}

			previous = error;
			history_time = past->time_us;
		}
	};

	static constexpr unsigned capacity = 120;
	TimestampedRingBuffer<Sample, capacity> history;
	Channel channels[2]{};
	unsigned phase{};
	int active{};
	PvtInput::Local origin{};
	double altitude{};
	bool vertical_origin{};
	matrix::Vector3d accumulated{};
	uint32_t corrections{};

	matrix::Vector3d project(const PvtInput::Result &fix, const matrix::Vector3d &offset)
	{
		// Reuse the MAX dateline-aware projection, without altering the receiver's own map.
		if (!origin.initialized) {
			origin.update(fix, 0, 0, false);
		}

		auto local = origin;
		local.update(fix, 0, 0, true);

		if (fix.xyz && !vertical_origin) {
			altitude = fix.alt;
			vertical_origin = true;
		}

		return matrix::Vector3d{local.east, local.north, fix.xyz ? local.up - altitude : 0.} - offset;
	}

	void reset()
	{
		history.reset();
		phase = 0;
		active = 0;
		origin = {};
		vertical_origin = false;
		accumulated.zero();
		corrections = 0;
		channels[0] = {};
		channels[1] = {};
	}

	const Sample *lookup(double delay, double frequency)
	{
		const double steps = delay * frequency / 10.;

		if (!(delay >= 0. && frequency > 0. && steps < capacity)) {
			return nullptr;
		}

		const unsigned lag = static_cast<unsigned>(steps) + (phase < 5 ? 1u : 0u);

		if (lag >= capacity) {
			return nullptr;
		}

		auto &entry = history[(history.get_newest_index() + capacity - lag) % capacity];
		return entry.time_us ? &entry : nullptr;
	}

	// Full-weight, small-error branch only. No additional vertical acceleration offset.
	bool correct(InertialPrediction &state, int selected, double dt)
	{
		if (selected < 0 || selected >= 2 || !channels[selected].group) {
			return true;
		}

		const auto &source = channels[selected];
		const int axes = source.group == 3 ? 3 : 2;
		matrix::Vector3d dp{}, dv{};

		for (int i = 0; i < axes; ++i) {
			const bool z = i == 2;
			accumulated(i) += source.position.rate(i) * dt;
			// Conservative minimum MAX envelope, pending stabilization extrema.
			const double limited = fmax(-100., fmin(100., accumulated(i)));
			dp(i) = static_cast<double>(z ? gains.z_s : gains.xy_s) * dt * limited;
			dv(i) = static_cast<double>(z ? gains.z_v : gains.xy_v) * dt * source.velocity.value(i);
		}

		if (!accumulated.isAllFinite() || !dp.isAllFinite() || !dv.isAllFinite()) {
			return false;
		}

		state.position += dp;
		state.velocity += dv;
		// MS_Position 0x6404, 0x6ff2: vertical starts at the delayed epoch.
		const matrix::Vector3d shift{dp(0), dp(1), dp(2) + dv(2) * source.delay};
		unsigned index = history.get_newest_index();

		for (unsigned n = 1; n <= capacity; ++n) {
			auto &entry = history[index];

			if (!entry.time_us) {
				break;
			}

			const double age = (n + (phase >= 5 ? 1u : 0u)) * (10. * dt);
			entry.position += shift - dv * age;
			entry.velocity += dv;
			index = history.prev(index);
		}

		// Remove the state correction from every peer, not just the selected receiver.
		matrix::Vector3d filtered{};

		for (int i = 0; i < 3; ++i) {
			const float pole = i == 2 ? gains.z_pos_fil : gains.xy_pos_fil;
			filtered(i) = shift(i) - dv(i) * static_cast<double>(2.f / pole);
		}

		accumulated -= filtered;

		for (auto &peer : channels) {
			if (!peer.group) {
				continue;
			}

			const int count = peer.group == 3 ? 3 : 2;

			for (int i = 0; i < count; ++i) {
				peer.previous(i) -= shift(i) - dv(i) * peer.delay;
				peer.position.value(i) -= filtered(i);
				peer.position.rate(i) -= dv(i);
				peer.velocity.value(i) -= dv(i);
			}
		}

		++corrections;
		return state.position.isAllFinite() && state.velocity.isAllFinite();
	}

	void store(uint64_t now, const InertialPrediction &state)
	{
		if (++phase == 10) {
			phase = 0;
			history.push({now, state.position, state.velocity});
		}
	}
};
}
