#pragma once

#if defined(CONFIG_MODULES_KTY_CONTROL)
#include <px4_platform_common/atomic.h>
#include <control_allocation/control_allocation/ControlAllocationPseudoInverse.hpp>
#endif

namespace kty
{
// Check the configured rotor group, never infer its size from the finite values.
template<typename Motors>
inline bool validMotorGroup(const Motors &motors, int count)
{
	if (count <= 0 || count > Motors::NUM_CONTROLS || !motors.timestamp || motors.timestamp_sample > motors.timestamp) {
		return false;
	}

	for (int i = 0; i < count; ++i) {
		const float minimum = (motors.reversible_flags & (1u << i)) ? -1.f : 0.f;

		if (!(motors.control[i] >= minimum && motors.control[i] <= 1.f)) { return false; }
	}

	return true;
}

#if defined(CONFIG_MODULES_KTY_CONTROL)
inline bool oneStopped(unsigned mask, int count)
{
	return count > 1 && count <= 16 && mask && !(mask & (mask - 1u)) && mask < (1u << count);
}

// A stop cannot authorize the first flight allocation. The anchor
// must be a complete command from the current authorization interval.
template<typename Proof>
inline bool anchoredStop(const Proof &proof, uint64_t edge)
{
	return oneStopped(proof.stop_mask, proof.motor_count) && proof.full_sample > edge
	       && proof.full_sample < proof.timestamp_sample;
}

// Single controller writer, output providers read only. Do not let an
// uncommitted CA_ROTOR_COUNT change authorize a partial first frame.
inline px4::atomic<int> &confirmedMotorCount()
{
	static px4::atomic<int> count{0};
	return count;
}

// Recheck A before trusting the last complete group's size. In
// particular the output task may run before KTY collects a changed
// layout. Do not put the full matrix on an output driver's stack.
inline bool activeMotorLayout(int count, uint64_t instance = 0, uint64_t revision = 0)
{
	static KtyAllocationSnapshot active{};
	static px4::atomic_bool busy{};
	bool expected = false;

	if (!busy.compare_exchange(&expected, true)) { return false; }

	const bool matches = KtyAllocationSnapshot::readAfter(0, active) && active.count == count
			     && (!instance || (instance == active.instance && revision == active.revision));
	busy.store(false);
	return matches;
}

template<typename Motors>
inline bool stationarySetpoint(const Motors &motors, int count)
{
	for (int i = 0; i < count; ++i) {
		if (!(fabsf(motors.control[i]) <= 0.f)) { return false; }
	}

	return true;
}

template<typename Motors>
inline bool validMotorGroup(const Motors &motors)
{
	const int count = confirmedMotorCount().load();
	return validMotorGroup(motors, count) && KtyAllocationSnapshot::latestColumns() == count;
}
#endif
}
