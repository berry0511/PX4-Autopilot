#pragma once

#include "HorizontalFeedback.hpp"

namespace kty
{
// Offline MS_Position +0x595a. Correction source, not the global map getter.
// One distinct observer per bound slot; wide denotes +88, not the global flag.
struct HorizontalSelection {
	struct Slot {
		GlobalErrorObserver *peer{};
		bool wide{};
		double trust{};

		bool eligible() const
		{
			return peer && peer->channel.group >= 2 && peer->stability.axis[0].present
			       && peer->stability.axis[1].present;
		}

		bool local() const
		{
			return !wide && eligible() && peer->stability.axis[0].stable && peer->stability.axis[1].stable;
		}

		double cost() const
		{
			double sum{};

			for (int i = 0; i < 2; ++i) {
				const double width = peer->stability.axis[i].range[1].width();
				const double excess = fabs(peer->channel.velocity.value(i)) - width;
				const double term = 5. * width + 3.5 * fmax(0., excess);
				sum += term * term;
			}

			return sqrt(sum) + trust;
		}
	};

	using Bank = Slot[GlobalSelection::count];

	struct Decision {
		int local{-1}, wide{-1}, captured{-1};
		double best{999999999.}, span{999999999.}, prior{99999999999.};
		bool correct{};
	};

	HorizontalCapture capture{};
	HorizontalFeedback feedback{};
	uint64_t lost_since{};
	int selected{-1};
	bool acquired{};

	Decision step(const Bank &slots, NavigationErrors &nav, InertialPrediction &state,
		      uint64_t now, double dt, double hz)
	{
		Decision d{};

		for (unsigned i = 0; i < GlobalSelection::count; ++i) {
			const auto &s = slots[i];

			if (d.local < 0 && s.local()) {
				d.local = static_cast<int>(i);
			}

			if (!s.wide || !s.eligible()) {
				continue;
			}

			const double cost = s.cost();

			if (cost < d.best) {
				d.wide = static_cast<int>(i);
				d.best = cost;
				const double x = s.peer->stability.axis[0].range[1].width();
				const double y = s.peer->stability.axis[1].range[1].width();
				d.span = sqrt(x * x + y * y);
			}
		}

		const Slot *prior = selected >= 0 && selected < static_cast<int>(GlobalSelection::count) && slots[selected].eligible() ? &slots[selected] : nullptr;

		if (prior) {
			d.prior = prior->cost();
		}

		if (!acquired) {
			if (!capture.step(feedback, nav, state, d.local >= 0 ? slots[d.local].peer : nullptr,
					  d.wide >= 0 ? slots[d.wide].peer : nullptr, hz)) {
				return d;
			}

			d.captured = d.span < 120. ? d.wide : d.local;

			for (const auto &slot : slots) {
				if (slot.eligible()) {
					capture.applyPeer(*slot.peer);
				}
			}

			acquired = true;
		}

		capture.ticks = 0;

		if (d.local < 0 && d.span > 300.) {
			if (!lost_since) {
				lost_since = now;
			}

			feedback.quality = fmaxf(1.f, static_cast<float>(static_cast<double>(feedback.quality) - 30. * dt));
			selected = -1;

			if (now > lost_since && now - lost_since > 3000000ULL) {
				acquired = false;
			}

			return d;
		}

		lost_since = 0;

		if (d.local >= 0) {
			if (!prior || !prior->local()) {
				selected = d.local;
			}

		} else if (!prior || !prior->wide || d.best - d.prior < -fmax(25., .3 * d.prior)) {
			selected = d.wide;
		}

		d.correct = selected >= 0;
		return d;
	}
};
}
