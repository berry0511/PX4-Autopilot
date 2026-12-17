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

	// MS_Position 0x4a40, 0x4f44. Only velocity envelope widths enter PVT arbitration.
	struct Envelope {
		double high{100.}, low{-100.};

		void update(double x, double dt)
		{
			high = x > high ? x : high + 3. * dt * (x - high);
			low = x < low ? x : low + 3. * dt * (x - low);
		}

		double span() const { return high - low; }
	};

	struct Channel {
		Envelope bounds[3]{};
		double xy_trust{}, z_trust{};

		TrackingDifferentiator position{}, velocity{};
		matrix::Vector3d previous{};
		uint64_t epoch{}, history_time{};
		int group{};
		double delay{};

		// Only offline observers opt into Z-only slots. The live PVT bank stays XY/XYZ.
		template<bool AllowZOnly = false>
		void observe(uint64_t session, int dimensions, const Sample *past, const matrix::Vector3d &measurement,
			     double dt, const Gains &cfg)
		{
			const bool z_only = AllowZOnly && dimensions == 1;

			if (!session || !past || (!z_only && dimensions != 2 && dimensions != 3)
			    || !(z_only ? std::isfinite(measurement(2)) : measurement.isAllFinite())) {
				*this = {};
				return;
			}

			auto error = z_only ? matrix::Vector3d{0., 0., measurement(2) - past->position(2)} : measurement - past->position;

			if (dimensions == 2) {
				error(2) = 0.;
			}

			if (epoch != session || (AllowZOnly && (group == 1) != z_only)) {
				*this = {};
				epoch = session;
				group = dimensions;
				position.value = previous = error;

			} else if (group != dimensions) {
				// A vertical dropout must not reset the horizontal observer.
				group = dimensions;
				bounds[2] = {};
				position.value(2) = previous(2) = error(2);
				position.rate(2) = position.second(2) = position.third(2) = 0.;
				velocity.value(2) = velocity.rate(2) = velocity.second(2) = velocity.third(2) = 0.;
			}

			// MS_Main.cpp slots 8–11 all default to 7. Difference at IMU rate, not PVT rate.
			if (!position.updateAxes(error, dt, cfg.xy_pos_fil, cfg.z_pos_fil)
			    || !velocity.updateAxes((error - previous) * (1. / dt), dt, cfg.xy_vel_fil, cfg.z_vel_fil)) {
				*this = {};
				return;
			}

			if (!z_only) {
				bounds[0].update(velocity.value(0), dt);
				bounds[1].update(velocity.value(1), dt);
			}

			if (group == 3 || z_only) {
				bounds[2].update(position.rate(2), dt);
			}

			previous = error;
			history_time = past->time_us;
		}
	};

	struct Choice {
		int index{-1};
		unsigned samples{};

		static double cost(const Channel &c, bool vertical)
		{
			if (vertical) {
				return 5. * fmax(c.bounds[2].span(), fabs(c.velocity.value(2))) + .2 * c.z_trust;
			}

			double sum{};

			for (int i = 0; i < 2; ++i) {
				const double width = c.bounds[i].span();
				const double term = 5. * width + 3.5 * fmax(0., fabs(c.velocity.value(i)) - width);
				sum += term * term;
			}

			return sqrt(sum) + c.xy_trust;
		}

		void update(const Channel (&input)[2], bool vertical, double hz)
		{
			int best = -1;
			double minimum = 1.e12, current = 1.e12, width = 1.e12;

			for (int i = 0; i < 2; ++i) {
				const auto &c = input[i];

				if (!c.group || (vertical && c.group != 3)) {
					continue;
				}

				const double score = cost(c, vertical);

				if (i == index) {
					current = score;
				}

				if (score < minimum) {
					best = i;
					minimum = score;
					width = vertical ? c.bounds[2].span() : hypot(c.bounds[0].span(), c.bounds[1].span());
				}
			}

			if (best < 0 || (!vertical && index >= 0 && width > 300.)) {
				*this = {};
				return;
			}

			if (index < 0) {
				if (width >= (vertical ? 70. : 120.)) {
					samples = 0;

				} else if (++samples >= hz) {
					index = best;
				}

			} else if (!std::isfinite(current) || minimum - current < -fmax(25., .3 * current)) {
				index = best;
			}
		}
	};

	Choice xy{}, z{};

	static constexpr unsigned capacity = 120;
	TimestampedRingBuffer<Sample, capacity> history;
	Channel channels[2]{};
	unsigned phase{};
	int active{};
	PvtInput::Local origin{};
	double altitude{};
	bool vertical_origin{};
	uint64_t vertical_start{};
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
		xy = {};
		z = {};
		phase = 0;
		active = 0;
		origin = {};
		vertical_origin = false;
		vertical_start = 0;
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
	bool correct(InertialPrediction &state, double dt)
	{
		xy.update(channels, false, 1. / dt);
		z.update(channels, true, 1. / dt);

		if (xy.index < 0 && z.index < 0) {
			accumulated.zero();
			return true;
		}

		matrix::Vector3d dp{}, dv{};

		for (int i = 0; i < 3; ++i) {
			const bool vertical = i == 2;
			const int selected = vertical ? z.index : xy.index;

			if (selected < 0) {
				accumulated(i) = 0.;
				continue;
			}

			const auto &source = channels[selected];
			accumulated(i) += source.position.rate(i) * dt;
			// Conservative minimum MAX envelope, pending stabilization extrema.
			const double limited = fmax(-100., fmin(100., accumulated(i)));
			dp(i) = static_cast<double>(vertical ? gains.z_s : gains.xy_s) * dt * limited;
			dv(i) = static_cast<double>(vertical ? gains.z_v : gains.xy_v) * dt * source.velocity.value(i);
		}

		if (!accumulated.isAllFinite() || !dp.isAllFinite() || !dv.isAllFinite()) {
			return false;
		}

		state.position += dp;
		state.velocity += dv;
		// MS_Position 0x6404, 0x6ff2: vertical starts at the delayed epoch.
		const matrix::Vector3d shift{dp(0), dp(1), dp(2) + dv(2) * (z.index >= 0 ? channels[z.index].delay : 0.)};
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
				peer.bounds[i].high -= dv(i);
				peer.bounds[i].low -= dv(i);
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
