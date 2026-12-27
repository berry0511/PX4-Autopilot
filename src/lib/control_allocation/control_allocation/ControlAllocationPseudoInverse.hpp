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
 * @file ControlAllocationPseudoInverse.hpp
 *
 * Simple Control Allocation Algorithm
 *
 * It computes the pseudo-inverse of the effectiveness matrix
 * Actuator saturation is handled by simple clipping, do not
 * expect good performance in case of actuator saturation.
 *
 * @author Julien Lecoeur <julien.lecoeur@gmail.com>
 */

#pragma once

#include "ControlAllocation.hpp"

#if defined(CONFIG_MODULES_KTY_CONTROL)
// Latest completed library calculation, not a motor publication, command
// receipt or proof of liveness. Includes all instances, even after deletion.
// Matrices are row-major. Only the first count actuator slots are meaningful.
struct KtyAllocationSnapshot {
	static constexpr int axes = ControlAllocation::NUM_AXES;
	static constexpr int slots = ControlAllocation::NUM_ACTUATORS;

	uint64_t sequence;       // successful snapshots in this process
	uint64_t instance;       // library object lifetime, not a vehicle ID
	uint64_t calculation;    // calls on this instance, including skipped records
	uint64_t revision;       // configuration epoch (matrix set or object assignment)
	int count;               // allocation columns, not necessarily motors
	int32_t airmode;
	bool sequential;
	bool stop_observed;
	bool stop_clean;
	uint32_t stop_mask;
	float effectiveness[axes * slots];
	float mix[slots * axes];
	float scale[axes];
	float control[axes];
	float control_trim[axes];
	float actuator_trim[slots];
	float minimum[slots];
	float maximum[slots];
	float raw[slots];        // before module overrides, slew, clip and publication

	// Nonblocking. Returns false without modifying out if busy or not newer.
	static bool readAfter(uint64_t sequence, KtyAllocationSnapshot &out);
	static uint32_t missedWrites();

	// Same last-record column count, not a receipt or a layout identity.
	// Output providers must not contend for the full matrix reader slot.
	static int latestColumns();

	// Match the last recorded layout without pinning a full matrix.
	static bool matchesLayout(int columns, uint64_t owner, uint64_t epoch);
};
#endif

class ControlAllocationPseudoInverse: public ControlAllocation
{
public:
	ControlAllocationPseudoInverse() = default;
	virtual ~ControlAllocationPseudoInverse() = default;

	void allocate() override;
	void setEffectivenessMatrix(const matrix::Matrix<float, NUM_AXES, NUM_ACTUATORS> &effectiveness,
				    const ActuatorVector &actuator_trim, const ActuatorVector &linearization_point, int num_actuators,
				    bool update_normalization_scale) override;
	void setMetricAllocation(bool metric_allocation) { _metric_allocation = metric_allocation; }

protected:
	matrix::Matrix<float, NUM_ACTUATORS, NUM_AXES> _mix;

	bool _mix_update_needed{false};
	bool _metric_allocation{false};

	/**
	 * Recalculate pseudo inverse if required.
	 *
	 */
	void updatePseudoInverse();

#if defined(CONFIG_MODULES_KTY_CONTROL)
	void recordCalculation(bool sequential, int32_t airmode);
#endif

private:
#if defined(CONFIG_MODULES_KTY_CONTROL)
	struct Trace {
		uint64_t instance{};
		uint64_t calculation{};
		uint64_t revision{};

		Trace() = default;
		// Copies are separate sources. Never inherit another object's ID.
		Trace(const Trace &other) : revision(other.revision) {}
		Trace &operator=(const Trace &)
		{
			++revision;
			return *this;
		}
	} _trace;
#endif
	void normalizeControlAllocationMatrix();
	void updateControlAllocationMatrixScale();
	bool _normalization_needs_update{false};
};
