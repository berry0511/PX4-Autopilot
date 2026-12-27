#pragma once

#include <uORB/topics/actuator_armed.h>
#ifdef __PX4_NUTTX
#include <px4_platform_common/micro_hal.h>
#else
#include <pthread.h>
#endif

namespace kty
{
// Single shared handoff in the flat PX4 image. A latest-only publication
// from multiple output providers could overwrite an unconsumed trip.
// No uORB, allocation, clock or driver calls under the guard.
class MotorDeadline
{
public:
	static constexpr uint64_t limit_us = 100000;

	static bool expired(uint64_t sample, uint64_t now)
	{
		return sample && now > sample && now - sample > limit_us;
	}

	// A decimated output can perpetually straddle two different latest
	// messages. Keep only already verified, published stop receipts. Never
	// use a neighbouring generation, even on collision or timer replay.
	template<typename Proof>
	static void remember(const Proof &proof)
	{
		Guard guard;
		state().history[proof.motor_generation % depth] = {proof.timestamp, proof.timestamp_sample,
				proof.full_sample, proof.motor_generation, proof.stop_mask};
	}

	static uint64_t anchor(unsigned generation, uint64_t published, uint64_t sample, unsigned mask)
	{
		Guard guard;
		const auto &r = state().history[generation % depth];
		return generation && r.generation == generation && r.published == published && r.sample == sample
		       && mask && r.mask == mask && r.full < sample ? r.full : 0;
	}

	// Commander owns the authorization epoch. A trip which won the
	// race against a kill/disarm edge must survive that transition;
	// only a new successful arming can retire it.
	static uint64_t synchronize(const actuator_armed_s &armed)
	{
		Guard guard;
		auto &s = state();
		const uint64_t arm = armed.armed ? armed.armed_time : 0;

		if (arm && arm != s.arm) { s.trip = {}; }

		s.arm = arm;
		s.edge = edge(armed);
		s.enabled = arm && !armed.kill && !armed.lockdown && !armed.termination
			    && !armed.in_esc_calibration_mode && !armed.force_motor_stop;
		return s.trip.arm;
	}

	// Shared across output modules. Check the original motor sample,
	// never the backup publisher's timestamp or the reader's wake time.
	static bool stop(const actuator_armed_s &armed, uint64_t complete, uint64_t sample, uint64_t now, bool *fault = nullptr)
	{
		if (fault) { *fault = false; }

		if (!armed.armed && !armed.termination) { return false; }
		if (armed.force_motor_stop) {
			if (fault) { *fault = true; }

			return true;
		}

		Guard guard;
		auto &s = state();

		if (s.trip.arm) {
			if (fault) { *fault = true; }

			return true;
		}

		// Native tests, calibration, manual kill and termination retain
		// their own policies unless a flight fault already requires stop.
		if (armed.termination || armed.in_esc_calibration_mode || armed.kill || armed.lockdown) { return false; }

		if (!s.enabled || armed.armed_time != s.arm || edge(armed) != s.edge || complete <= s.edge) {
			return true;
		}

		// A delayed frame may be older than the last complete group.
		// Once opened, either deadline can be the first observed expiry.
		const bool late_sample = sample > s.edge && expired(sample, now);

		if (expired(complete, now) || late_sample) {
			if (fault) { *fault = true; }

			s.trip = {s.arm, s.edge, late_sample ? sample : complete, now};
			return true;
		}

		return sample <= s.edge || sample > now;
	}

private:
	struct Trip {
		uint64_t arm, edge, sample, detected;
	};

	// 100 ms at 800 Hz plus margin. Overwrite loses evidence, never
	// extends its lifetime. No uORB subscriber queue changes.
	static constexpr unsigned depth = 128;
	struct Receipt {
		uint64_t published, sample, full;
		unsigned generation, mask;
	};

	struct State {
		uint64_t arm, edge;
		bool enabled;
		Trip trip;
		Receipt history[depth];
	};

	static State &state()
	{
		static State shared{};
		return shared;
	}

	static uint64_t edge(const actuator_armed_s &armed)
	{
		return armed.armed_time > armed.authorization_timestamp ? armed.armed_time : armed.authorization_timestamp;
	}

	struct Guard {
#ifdef __PX4_NUTTX
		irqstate_t flags{px4_enter_critical_section()};
		~Guard() { px4_leave_critical_section(flags); }
#else
		static pthread_mutex_t &mutex()
		{
			static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
			return lock;
		}

		Guard() { pthread_mutex_lock(&mutex()); }
		~Guard() { pthread_mutex_unlock(&mutex()); }
#endif
	};
};
}
