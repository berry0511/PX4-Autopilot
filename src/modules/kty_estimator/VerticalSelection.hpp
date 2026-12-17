#pragma once

#include "VerticalFeedback.hpp"
#include "GyroHistory.hpp"

namespace kty
{
// Offline MAX MS_Position +0x50f8..56d2. One observer per bound Z slot.
struct VerticalSelection {
	struct Slot {
		GlobalErrorObserver *peer{};
		bool wide{};
		double trust{}, long_trust{};

		bool valid() const
		{
			return peer && (peer->channel.group == 3 || peer->channel.group == 1)
			       && peer->stability.axis[2].present;
		}

		const GlobalStability::Range &range() const { return peer->stability.axis[2].range[1]; }

		double cost() const
		{
			const double width = range().width();
			return 5. * (width + fmax(0., fabs(peer->channel.velocity.value(2)) - width)) + .2 * trust;
		}

		double longCost() const { return peer->stability.axis[2].health + long_trust; }
	};

	using Bank = Slot[GlobalSelection::count];
	struct Decision {
		int best{-1};
		double cost{999999999.}, span{999999999.}, long_cost{999999999.}, prior{99999999999.};
		bool captured{}, correct{}, guarded{};
	};

	int primary{-1}, auxiliary{-1}, previous_auxiliary{-1};
	bool acquired{};
	uint16_t ticks{};
	double residual{};
	VerticalFeedback feedback{};

	static bool valid(const Bank &slots, int id)
	{
		return id >= 0 && id < static_cast<int>(GlobalSelection::count) && slots[id].valid();
	}

	static void capture(const Bank &slots, int id, NavigationErrors &nav, InertialPrediction &state)
	{
		const auto &range = slots[id].range();
		const double delta = .5 * (range.hi + range.lo);
		state.velocity(2) += delta;
		unsigned index = nav.history.get_newest_index();

		for (unsigned n = 0; n < NavigationErrors::capacity; ++n) {
			auto &entry = nav.history[index];

			if (!entry.time_us) {
				break;
			}

			entry.position(2) = 0.;
			entry.velocity(2) += delta;
			index = nav.history.prev(index);
		}

		for (const auto &s : slots) {
			if (s.valid()) {
				auto &c = s.peer->channel;
				auto &bounds = s.peer->stability.axis[2].range[1];
				c.previous(2) += delta * c.delay;
				c.position.rate(2) -= delta;
				c.velocity.value(2) -= delta;
				c.bounds[2].high -= delta;
				c.bounds[2].low -= delta;
				bounds.hi -= delta;
				bounds.lo -= delta;
			}
		}
	}

	// On correct, call feedback.prepare exactly once for primary to integrate its rate.
	Decision step(const Bank &slots, NavigationErrors &nav, InertialPrediction &state, double dt, double hz)
	{
		Decision d{};
		bool local_stable = false;

		if (valid(slots, auxiliary) && slots[auxiliary].wide) {
			d.long_cost = slots[auxiliary].longCost();

		} else {
			auxiliary = -1;
		}

		for (unsigned i = 0; i < GlobalSelection::count; ++i) {
			const auto &s = slots[i];

			if (!s.valid()) {
				continue;
			}

			if (!s.wide) {
				local_stable |= s.peer->stability.axis[2].stable;
				continue;
			}

			const double score = s.cost();

			if (score < d.cost) {
				d.best = static_cast<int>(i);
				d.cost = score;
				d.span = s.range().width();
			}

			// Only challengers need span < 50. Hysteresis applies at each slot.
			if (s.range().width() < 50. && s.longCost() - d.long_cost < -fmax(25., .3 * d.long_cost)) {
				auxiliary = static_cast<int>(i);
				d.long_cost = s.longCost();
			}
		}

		if (valid(slots, primary)) {
			d.prior = slots[primary].cost();
		}

		if (!acquired) {
			nav.accumulated(2) = residual = 0.;
			feedback.quality = 0.f;

			if (d.span >= 70.) {
				ticks = 0;
				return d;
			}

			if (++ticks < hz) {
				return d;
			}

			capture(slots, d.best, nav, state);
			d.captured = acquired = true;
		}

		ticks = 0;

		if (d.best < 0) {
			acquired = false;
			previous_auxiliary = -1;
			residual = 0.;

			// +53e6 clears acquisition; +56e6 integrates once before +56ee skips feedback.
			if (!local_stable && valid(slots, primary) && !slots[primary].wide) {
				nav.accumulated(2) += dt * slots[primary].peer->channel.position.rate(2);

			} else {
				// Never follow a retired slot or an invalid replacement index.
				primary = -1;
				d.guarded = true;
			}

			return d;
		}

		if (!valid(slots, primary) || !slots[primary].wide || d.cost - d.prior < -fmax(25., .3 * d.prior)) {
			primary = d.best;
		}

		if (d.long_cost < 500. && valid(slots, auxiliary)) {
			const auto &s = slots[auxiliary];
			residual += dt * (s.peer->channel.position.rate(2) - slots[primary].peer->channel.position.rate(2));
			const double span = s.range().width();
			const double gain = span < 15. ? .01 : (15. / span) * .01;
			const double transfer = fmax(-1000., fmin(1000., residual)) * (dt * gain);
			residual -= transfer;
			nav.accumulated(2) += transfer;

		} else {
			residual = 0.;
		}

		if (previous_auxiliary != auxiliary) {
			residual = 0.;
			previous_auxiliary = auxiliary;
		}

		d.correct = true;
		return d;
	}

	// Offline normal Z pass, after all observers and before XY and the shared history store.
	// resolve(delay) returns a borrowed MAX-frame quaternion or nullptr on a lookup miss.
	template<typename Resolve>
	Decision correctBank(const Bank &slots, NavigationErrors &nav, InertialPrediction &state,
			     double dt, double hz, double timer_gap, Resolve resolve)
	{
		const auto decision = step(slots, nav, state, dt, hz);

		if (!decision.correct) {
			return decision;
		}

		const auto &source = *slots[primary].peer;
		const auto correction = feedback.prepare(nav, source, dt, timer_gap, resolve(source.channel.delay));
		correction.apply(state, nav, dt);

		for (const auto &slot : slots) {
			if (slot.valid()) {
				correction.applyPeer(*slot.peer);
			}
		}

		return decision;
	}

	// Separate gyro and navigation rates. The owner's ring is read synchronously.
	Decision correctWithHistory(const Bank &slots, NavigationErrors &nav, InertialPrediction &state,
				    double dt, double hz, double timer_gap, const GyroHistory &history,
				    double gyro_hz, const matrix::Quatd &heading, const matrix::Quatd &correction)
	{
		matrix::Quatd attitude{};
		auto resolve = [&](double delay) -> const matrix::Quatd * {
			return history.attitude(delay, gyro_hz, heading, correction, attitude) ? &attitude : nullptr;
		};
		return correctBank(slots, nav, state, dt, hz, timer_gap, resolve);
	}
};
}
