/****************************************************************************
 *
 *   Copyright (c) 2019 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file ControlAllocationPseudoInverse.cpp
 *
 * Simple Control Allocation Algorithm
 *
 * @author Julien Lecoeur <julien.lecoeur@gmail.com>
 */

#include "ControlAllocationPseudoInverse.hpp"

#if defined(CONFIG_MODULES_KTY_CONTROL)
#include <px4_platform_common/atomic.h>

namespace
{
px4::atomic_bool writing{};
px4::atomic<int> pinned{}; // 0 = free, otherwise slot + 1
px4::atomic<int> published{};
px4::atomic<int> recorded_columns{0};
// Single writer under writing. Only actual layout changes advance this
// sequence. Use lock-free words on H743, including both halves of each ID.
px4::atomic<uint32_t> layout_sequence{0};
px4::atomic<uint32_t> owner_lo{0}, owner_hi{0};
px4::atomic<uint32_t> epoch_lo{0}, epoch_hi{0};
px4::atomic<uint32_t> missed_writes{};
KtyAllocationSnapshot snapshots[2]{};
// Independent of pinned readers. Never mutate a published matrix.
px4::atomic<uint32_t> stopped[2]{};
px4::atomic_bool observed[2]{};
px4::atomic_bool clean_slots[2]{};
uint64_t last_sequence{};
uint64_t last_instance{};
}

bool KtyAllocationSnapshot::readAfter(uint64_t previous, KtyAllocationSnapshot &out)
{
	const int index = published.load();
	int free_slot = 0;

	if (!pinned.compare_exchange(&free_slot, index + 1)) { return false; }

	// A writer that selected its slot before the pin must have left
	// before we can read. Subsequent writers will avoid this slot.
	const bool newer = !writing.load() && published.load() == index && snapshots[index].sequence > previous;

	if (newer) {
		out = snapshots[index];
		out.stop_observed = observed[index].load();
		out.stop_clean = out.stop_observed && clean_slots[index].load();
		out.stop_mask = out.stop_observed ? stopped[index].load() : 0;
	}

	pinned.store(0);
	return newer;
}

int KtyAllocationSnapshot::latestColumns()
{
	return recorded_columns.load();
}

bool KtyAllocationSnapshot::matchesLayout(int columns, uint64_t owner, uint64_t epoch)
{
	const uint32_t start = layout_sequence.load();

	// Never wait for a writer or reuse an old identity across a change.
	// A single check must span fewer than 2^31 layout changes.
	return !(start & 1u) && columns > 0 && recorded_columns.load() == columns
	       && owner_lo.load() == static_cast<uint32_t>(owner) && owner_hi.load() == static_cast<uint32_t>(owner >> 32)
	       && epoch_lo.load() == static_cast<uint32_t>(epoch) && epoch_hi.load() == static_cast<uint32_t>(epoch >> 32)
	       && layout_sequence.load() == start;
}

uint32_t KtyAllocationSnapshot::missedWrites()
{
	return missed_writes.load();
}

void ControlAllocation::recordMotorStop(ActuatorBitmask mask)
{
	const auto ticket = _stop_ticket.sequence;
	_stop_ticket.sequence = 0;
	bool expected = false;

	if (!ticket || !writing.compare_exchange(&expected, true)) { return; }

	const int index = published.load();

	if (snapshots[index].sequence == ticket) {
		// An already invalid value must not acquire a stop exemption.
		bool clean = true;

		for (int i = 0; mask && i < _num_actuators; ++i) {
			if ((mask & (1u << i)) && !std::isfinite(_actuator_sp(i))) { clean = false; }
		}

		clean_slots[index].store(clean);
		stopped[index].store(mask);
		observed[index].store(true);
	}

	writing.store(false);
}

void ControlAllocationPseudoInverse::recordCalculation(bool sequential, int32_t airmode)
{
	_stop_ticket.sequence = 0;
	++_trace.calculation;
	bool expected = false;

	// Never wait for a diagnostic reader or another allocator.
	if (!writing.compare_exchange(&expected, true)) {
		missed_writes.fetch_add(1);
		return;
	}

	if (!_trace.instance) { _trace.instance = ++last_instance; }

	const auto &previous = snapshots[published.load()];
	const bool changed = previous.instance != _trace.instance || previous.revision != _trace.revision
			     || previous.count != _num_actuators;

	if (changed) {
		layout_sequence.fetch_add(1);
	}

	// One reader cannot cause a missed write. Multiple writers may
	// contend, so the per-instance calculation count includes losses.
	const int index = pinned.load() == 1 ? 1 : 0;
	auto &latest = snapshots[index];
	latest.sequence = ++last_sequence;
	latest.instance = _trace.instance;
	latest.calculation = _trace.calculation;
	latest.revision = _trace.revision;
	latest.count = _num_actuators;
	latest.sequential = sequential;
	latest.airmode = airmode;
	_effectiveness.copyTo(latest.effectiveness);
	_mix.copyTo(latest.mix);
	_control_allocation_scale.copyTo(latest.scale);
	_control_sp.copyTo(latest.control);
	_control_trim.copyTo(latest.control_trim);
	_actuator_trim.copyTo(latest.actuator_trim);
	_actuator_min.copyTo(latest.minimum);
	_actuator_max.copyTo(latest.maximum);
	_actuator_sp.copyTo(latest.raw);
	observed[index].store(false);
	_stop_ticket.sequence = latest.sequence;
	published.store(index);
	recorded_columns.store(latest.count);

	if (changed) {
		owner_lo.store(static_cast<uint32_t>(latest.instance));
		owner_hi.store(static_cast<uint32_t>(latest.instance >> 32));
		epoch_lo.store(static_cast<uint32_t>(latest.revision));
		epoch_hi.store(static_cast<uint32_t>(latest.revision >> 32));
		layout_sequence.fetch_add(1);
	}

	writing.store(false);
}
#endif

void
ControlAllocationPseudoInverse::setEffectivenessMatrix(
	const matrix::Matrix<float, ControlAllocation::NUM_AXES, ControlAllocation::NUM_ACTUATORS> &effectiveness,
	const ActuatorVector &actuator_trim, const ActuatorVector &linearization_point, int num_actuators,
	bool update_normalization_scale)
{
	ControlAllocation::setEffectivenessMatrix(effectiveness, actuator_trim, linearization_point, num_actuators,
			update_normalization_scale);

#if defined(CONFIG_MODULES_KTY_CONTROL)
	++_trace.revision;
#endif
	_mix_update_needed = true;
	_normalization_needs_update = update_normalization_scale;

	if (_metric_allocation && update_normalization_scale) {
		// adding #include <px4_platform_common/log.h> + PX4_WARN leads to failed linking on test
		_normalization_needs_update = false;
	}
}

void
ControlAllocationPseudoInverse::updatePseudoInverse()
{
	if (_mix_update_needed) {
		matrix::geninv(_effectiveness, _mix);

		if (!_metric_allocation) {
			if (_normalization_needs_update && !_had_actuator_failure) {
				updateControlAllocationMatrixScale();
				_normalization_needs_update = false;
			}

			normalizeControlAllocationMatrix();
		}

		_mix_update_needed = false;
	}
}

void
ControlAllocationPseudoInverse::updateControlAllocationMatrixScale()
{
	// Same scale on roll and pitch
	if (_normalize_rpy) {

		int num_non_zero_roll_torque = 0;
		int num_non_zero_pitch_torque = 0;

		for (int i = 0; i < _num_actuators; i++) {

			if (fabsf(_mix(i, 0)) > 1e-3f) {
				++num_non_zero_roll_torque;
			}

			if (fabsf(_mix(i, 1)) > 1e-3f) {
				++num_non_zero_pitch_torque;
			}
		}

		float roll_norm_scale = 1.f;

		if (num_non_zero_roll_torque > 0) {
			roll_norm_scale = sqrtf(_mix.col(0).norm_squared() / (num_non_zero_roll_torque / 2.f));
		}

		float pitch_norm_scale = 1.f;

		if (num_non_zero_pitch_torque > 0) {
			pitch_norm_scale = sqrtf(_mix.col(1).norm_squared() / (num_non_zero_pitch_torque / 2.f));
		}

		_control_allocation_scale(0) = fmaxf(roll_norm_scale, pitch_norm_scale);
		_control_allocation_scale(1) = _control_allocation_scale(0);

		// Scale yaw separately
		_control_allocation_scale(2) = _mix.col(2).max();

	} else {
		_control_allocation_scale(0) = 1.f;
		_control_allocation_scale(1) = 1.f;
		_control_allocation_scale(2) = 1.f;
	}

	// Scale thrust by the sum of the individual thrust axes, and use the scaling for the Z axis if there's no actuators
	// (for tilted actuators)
	_control_allocation_scale(THRUST_Z) = 1.f;

	for (int axis_idx = 2; axis_idx >= 0; --axis_idx) {
		int num_non_zero_thrust = 0;
		float norm_sum = 0.f;

		for (int i = 0; i < _num_actuators; i++) {
			float norm = fabsf(_mix(i, 3 + axis_idx));
			norm_sum += norm;

			if (norm > FLT_EPSILON) {
				++num_non_zero_thrust;
			}
		}

		if (num_non_zero_thrust > 0) {
			_control_allocation_scale(3 + axis_idx) = norm_sum / num_non_zero_thrust;

		} else {
			_control_allocation_scale(3 + axis_idx) = _control_allocation_scale(THRUST_Z);
		}
	}
}

void
ControlAllocationPseudoInverse::normalizeControlAllocationMatrix()
{
	if (_control_allocation_scale(0) > FLT_EPSILON) {
		_mix.col(0) /= _control_allocation_scale(0);
		_mix.col(1) /= _control_allocation_scale(1);
	}

	if (_control_allocation_scale(2) > FLT_EPSILON) {
		_mix.col(2) /= _control_allocation_scale(2);
	}

	if (_control_allocation_scale(3) > FLT_EPSILON) {
		_mix.col(3) /= _control_allocation_scale(3);
		_mix.col(4) /= _control_allocation_scale(4);
		_mix.col(5) /= _control_allocation_scale(5);
	}

	// Set all the small elements to 0 to avoid issues
	// in the control allocation algorithms
	for (int i = 0; i < _num_actuators; i++) {
		for (int j = 0; j < NUM_AXES; j++) {
			if (fabsf(_mix(i, j)) < 1e-3f) {
				_mix(i, j) = 0.f;
			}
		}
	}
}

void
ControlAllocationPseudoInverse::allocate()
{
	//Compute new gains if needed
	updatePseudoInverse();

	_prev_actuator_sp = _actuator_sp;

	// Allocate
	_actuator_sp = _actuator_trim + _mix * (_control_sp - _control_trim);

#if defined(CONFIG_MODULES_KTY_CONTROL)
	recordCalculation(false, -1);
#endif
}
