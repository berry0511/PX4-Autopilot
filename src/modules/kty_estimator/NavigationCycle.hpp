#pragma once

#include "GlobalPvtGate.hpp"
#include "HorizontalSelection.hpp"
#include "VerticalSelection.hpp"

namespace kty
{
// Offline MS_Position normal branch. One owner, one cycle per accepted prediction.
// Rebind each active slot exactly once before step, including repeated reports.
struct NavigationCycle {
	struct Result {
		VerticalSelection::Decision z;
		HorizontalSelection::Decision xy;
	};

	VerticalSelection vertical{};
	HorizontalSelection horizontal{};

	void observe(unsigned index, GlobalPvtGate &gate, GlobalErrorObserver &peer, GlobalSelection::Slot &slot,
		     uint64_t session, NavigationErrors &nav, double hz, uint64_t now)
	{
		if (index >= GlobalSelection::count) {
			return;
		}

		gate.observeDelayed(peer, slot, session, nav, hz, now);
		_z[index] = {&peer, gate.wide, gate.z_trust, gate.z_lt_trust};
		_xy[index] = {&peer, gate.wide, gate.xy_trust};
	}

	Result step(NavigationErrors &nav, InertialPrediction &state, uint64_t now, double hz, double timer_gap,
		    const GyroHistory &history, double gyro_hz, const matrix::Quatd &heading, const matrix::Quatd &correction)
	{
		const double dt = 1. / hz;
		Result result{};
		result.z = vertical.correctWithHistory(_z, nav, state, dt, hz, timer_gap, history, gyro_hz, heading, correction);
		result.xy = horizontal.step(_xy, nav, state, now, dt, hz);

		if (result.xy.correct) {
			const auto &source = *_xy[horizontal.selected].peer;
			const auto feedback = horizontal.feedback.prepare(nav, source, dt, true);
			feedback.apply(state, nav, dt);

			for (const auto &slot : _xy) {
				if (slot.eligible()) {
					feedback.applyPeer(*slot.peer);
				}
			}
		}

		// +65fc: advance even if neither axis acquired, never once per axis.
		nav.store(now, state);

		for (unsigned i = 0; i < GlobalSelection::count; ++i) {
			_z[i] = {};
			_xy[i] = {};
		}

		return result;
	}

private:
	VerticalSelection::Bank _z{};
	HorizontalSelection::Bank _xy{};
};
}
