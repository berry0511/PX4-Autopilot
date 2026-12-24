#pragma once

#include "GlobalPvtGate.hpp"
#include "HeadingFrames.hpp"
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

	// At the first accepted IMU sample of a new epoch, before gyro push.
	// Transport and attitude owners separately reset their input trackers.
	template<unsigned N>
	void resetImu(uint64_t sample, NavigationErrors &nav, InertialPrediction &state, GyroHistory &gyro,
		      GlobalPvtGate (&gates)[N], GlobalErrorObserver (&peers)[N], GlobalSelection::Slot (&slots)[N])
	{
		static_assert(N <= GlobalSelection::count, "too many navigation slots");
		*this = {};
		state = {};
		gyro.reset();
		nav.reset();
		nav.altitude = 0.;

		for (unsigned i = 0; i < N; ++i) {
			gates[i].resetImu(sample);
			peers[i] = {};
			slots[i] = {};
		}
	}

	// Offline MS_Position +0xc4..1b6, before observation. Only the Up row
	// uses bias-corrected specific force. The stored bias is FLU cm/s^2.
	bool predictPx4(NavigationErrors &nav, InertialPrediction &state, const matrix::Quatd &attitude,
			const matrix::Vector3d &specific_frd, double dt, double force_dt = 0.) const
	{
		const auto &bias = vertical.feedback.body_bias;
		const matrix::Vector3d bias_frd{bias(0), -bias(1), -bias(2)};
		const auto force = specific_frd * 100.;
		const auto ned = attitude.rotateVector(force);
		const auto corrected = attitude.rotateVector(force - bias_frd);
		const matrix::Vector3d acceleration{ned(1), ned(0), -corrected(2) - 980.665};

		if (!acceleration.isAllFinite() || !(dt > 0.) || !std::isfinite(dt)) {
			state = {};
			return false;
		}

		// PX4 reports a boxcar mean over delta_velocity_dt. Preserve
		// its impulse on the gyro clock; never weight a short and long
		// force window equally. Keep synchronous MAX arithmetic intact.
		if (fabs(force_dt) <= 0. || fabs(force_dt - dt) <= 0.) {
			state.advance(acceleration, dt, horizontal.acquired, vertical.acquired);
		} else {
			if (!(force_dt > 0.) || !std::isfinite(force_dt)) { return false; }
			state.advance(acceleration * (force_dt / dt), dt, horizontal.acquired, vertical.acquired);
		}

		if (!state.position.isAllFinite() || !state.velocity.isAllFinite()) {
			state = {};
			return false;
		}

		// +18b0 and +1934: clear before delayed observation, not on the
		// selection tick that revoked readiness. Keep the other axis and ring timing.
		if (!horizontal.acquired || !vertical.acquired) {
			for (unsigned j = 0; j < NavigationErrors::capacity; ++j) {
				auto &sample = nav.history[j];

				if (!horizontal.acquired) {
					sample.position(0) = sample.position(1) = 0.;
					sample.velocity(0) = sample.velocity(1) = 0.;
				}

				if (!vertical.acquired) {
					sample.position(2) = sample.velocity(2) = 0.;
				}
			}
		}

		return true;
	}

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

	void observeReceiver(unsigned index, GlobalPvtGate &gate, GlobalErrorObserver &peer, GlobalSelection::Slot &slot,
			     const PvtInput &input, const PvtLever &arm, NavigationErrors &nav, double hz, uint64_t now)
	{
		if (index < GlobalSelection::count) {
			const uint64_t session = gate.updateReceiver(input, arm, peer, now);
			observe(index, gate, peer, slot, session, nav, hz, now);
		}
	}

	Result step(NavigationErrors &nav, InertialPrediction &state, uint64_t now, double hz, double timer_gap,
		    const GyroHistory &history, double gyro_hz, const matrix::Quatd &heading, const matrix::Quatd &correction)
	{
		const double dt = 1. / hz;
		Result result{};
		result.z = vertical.correctWithHistory(_z, nav, state, dt, hz, timer_gap, history, gyro_hz, heading, correction);
		return finish(result, nav, state, now, hz);
	}

	// KTY stores unaligned FRD gyro integrals, not MAX FLU history. Convert only
	// successful queries; a missing sample must retain the MAX identity fallback.
	static bool delayedMax(const GyroHistory &history, double delay, double gyro_hz, const HeadingFrames &frames,
			       const matrix::Quatd &alignment, matrix::Quatd &out)
	{
		matrix::Quatd q;

		if (!history.attitude(delay, gyro_hz, frames.absolute, frames.correction * alignment, q)) {
			return false;
		}

		constexpr double half_sqrt = 0.7071067811865475244;
		out = matrix::Quatd{half_sqrt, 0., 0., half_sqrt} * matrix::Quatd{q(0), q(1), -q(2), -q(3)};
		return true;
	}

	Result stepPx4(NavigationErrors &nav, InertialPrediction &state, uint64_t now, double hz, double timer_gap,
		       const GyroHistory &history, double gyro_hz, const HeadingFrames &frames, const matrix::Quatd &alignment)
	{
		matrix::Quatd attitude{};
		auto resolve = [&](double delay) -> const matrix::Quatd * {
			return delayedMax(history, delay, gyro_hz, frames, alignment, attitude) ? &attitude : nullptr;
		};
		Result result{};
		result.z = vertical.correctBank(_z, nav, state, 1. / hz, hz, timer_gap, resolve);
		return finish(result, nav, state, now, hz);
	}

private:
	Result finish(Result result, NavigationErrors &nav, InertialPrediction &state, uint64_t now, double hz)
	{
		const double dt = 1. / hz;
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

	VerticalSelection::Bank _z{};
	HorizontalSelection::Bank _xy{};
};
}
