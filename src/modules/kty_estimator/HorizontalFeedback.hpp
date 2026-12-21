#pragma once

#include "GlobalFeedback.hpp"

namespace kty
{
// Offline MS_Position +0x6128: valid selected index, before the normal XY history update.
struct HorizontalFeedback {
	matrix::Vector2<double> peak{};
	float quality{};

	GlobalFeedback prepare(NavigationErrors &nav, const GlobalErrorObserver &source, double dt, bool enabled)
	{
		const auto &channel = source.channel;
		matrix::Vector3d dp{}, dv{};

		// MAX integrates both selected rates before checking the correction gates.
		for (int i = 0; i < 2; ++i) {
			nav.accumulated(i) += channel.position.rate(i) * dt;
		}

		if (!enabled || channel.group < 2 || !source.stability.axis[0].present || !source.stability.axis[1].present) {
			return GlobalFeedback(dp, dv, 0., 0., nav.gains);
		}

		const auto &x = source.stability.axis[0].range[1];
		const auto &y = source.stability.axis[1].range[1];
		const double span = sqrt(x.width() * x.width() + y.width() * y.width());
		const double shared = span < 20. ? 1. : 20. / span;
		const float target = static_cast<float>(shared * 100.);
		quality = fmaxf(1.f, quality > target ? target :
				static_cast<float>(static_cast<double>(quality) + .7 * dt * static_cast<double>(target - quality)));

		for (int i = 0; i < 2; ++i) {
			const auto &range = source.stability.axis[i].range[1];
			const double extreme = fmax(range.hi, -range.lo);
			// Different decay factors in the X and Y instruction sequences.
			const double decay = i == 0 ? dt : .5 * dt;
			peak(i) = peak(i) > extreme ? peak(i) + decay * (extreme - peak(i)) : extreme;
			const double weight = range.width() < 20. ? 1. : 20. / range.width();
			const double kp = weight * static_cast<double>(nav.gains.xy_s);
			double error = nav.accumulated(i);

			if (kp > .001) {
				const double limit = fmax(100., 2. * peak(i) / kp);
				error = fmax(-limit, fmin(limit, error));
			}

			dp(i) = dt * kp * error;
			dv(i) = dt * (shared * static_cast<double>(nav.gains.xy_v)) * channel.velocity.value(i);
		}

		return GlobalFeedback(dp, dv, 0., 0., nav.gains);
	}
};

// MS_Position +0x5c00 and +0x6a20. Caller supplies pre-ranked candidates.
// Execute only while unacquired. A successful step is a one-shot history reset.
struct HorizontalCapture {
	uint16_t ticks{};
	matrix::Vector2<double> delta{};

	bool step(HorizontalFeedback &feedback, NavigationErrors &nav, InertialPrediction &state,
		  const GlobalErrorObserver *stable_local, const GlobalErrorObserver *wide, double hz)
	{
		nav.accumulated(0) = nav.accumulated(1) = 0.;
		feedback.quality = 0.f;
		delta.zero();
		const auto *source = stable_local;

		if (wide) {
			const double x = wide->stability.axis[0].range[1].width();
			const double y = wide->stability.axis[1].range[1].width();

			if (sqrt(x * x + y * y) < 120.) {
				source = wide;
			}
		}

		if (!source) {
			ticks = 0;
			return false;
		}

		if (++ticks < hz) {
			return false;
		}

		for (int i = 0; i < 2; ++i) {
			const auto &range = source->stability.axis[i].range[1];
			delta(i) = .5 * (range.hi + range.lo);
			state.velocity(i) += delta(i);
		}

		unsigned index = nav.history.get_newest_index();

		for (unsigned n = 0; n < NavigationErrors::capacity; ++n) {
			auto &entry = nav.history[index];

			if (!entry.time_us) {
				break;
			}

			for (int i = 0; i < 2; ++i) {
				entry.position(i) = 0.;
				entry.velocity(i) += delta(i);
			}

			index = nav.history.prev(index);
		}

		return true;
	}

	void applyPeer(GlobalErrorObserver &peer) const
	{
		auto &c = peer.channel;

		if (c.group < 2) {
			return;
		}

		for (int i = 0; i < 2; ++i) {
			auto &range = peer.stability.axis[i].range[1];
			c.previous(i) += delta(i) * c.delay;
			c.position.rate(i) -= delta(i);
			c.velocity.value(i) -= delta(i);
			c.bounds[i].high -= delta(i);
			c.bounds[i].low -= delta(i);
			range.hi -= delta(i);
			range.lo -= delta(i);
		}
	}
};
}
