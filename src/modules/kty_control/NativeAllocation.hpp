#pragma once

#include "QuadRateLoop.hpp"
#include <ControlAllocationPseudoInverse.hpp>
#include <ActuatorEffectivenessRotors.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/vehicle_torque_setpoint.h>

namespace kty
{
// ControlAllocatorStatus has no sample ID and is rate limited. Project the
// actual allocated motor sample with PX4's geometry and normalization instead.
// Never call allocate(): only the stock control_allocator computes motors.
class NativeAllocation : private ControlAllocationPseudoInverse, private ModuleParams
{
public:
	NativeAllocation() : ModuleParams(nullptr), _rotors(this) {}

	bool configure()
	{
		ModuleParams::updateParams();
		_matrix.setZero();
		const auto &geometry = _rotors.geometry();

		if (geometry.num_rotors != 4 || ActuatorEffectivenessRotors::computeEffectivenessMatrix(geometry, _matrix) != 4) {
			return false;
		}

		// PX4 discards weak rows. The supported 4001 geometry must have
		// authority on all four controlled axes.
		const int axes[]{ROLL, PITCH, YAW, THRUST_Z};

		for (int axis : axes) {
			bool effective = false;
			for (int i = 0; i < 4; ++i) { effective |= fabsf(_matrix(axis, i)) > .05f; }

			if (!effective) { return false; }
		}

		ActuatorVector max{};
		max.setAll(1.f);
		setActuatorMax(max);
		setActuatorMin({});
		setNormalizeRPY(true);
		setEffectivenessMatrix(_matrix, {}, {}, 4, true);
		updatePseudoInverse();
		return true;
	}

	bool publish(const QuadRateLoop::Trace &trace, uint64_t now)
	{
		vehicle_torque_setpoint_s torque{};
		vehicle_thrust_setpoint_s thrust{};
		torque.timestamp = thrust.timestamp = now;
		torque.timestamp_sample = thrust.timestamp_sample = trace.allocation_time;
		// FLU -> FRD. MAX uses percentage points over the 90-point active
		// span; PX4's normalized X roll/pitch basis is 1/sqrt(2).
		torque.xyz[0] = static_cast<float>(trace.request(0) * rp);
		torque.xyz[1] = static_cast<float>(-trace.request(1) * rp);
		torque.xyz[2] = static_cast<float>(-trace.request(2) * yaw);
		thrust.xyz[2] = static_cast<float>(-trace.throttle * .01);

		// The torque publication schedules the allocator.
		if (!_thrust.publish(thrust) || !_torque.publish(torque)) { return false; }

		_sent = trace.allocation_time;
		return true;
	}

	void clear(uint64_t now)
	{
		if (_sent) {
			vehicle_thrust_setpoint_s thrust{};
			vehicle_torque_setpoint_s torque{};
			thrust.timestamp = torque.timestamp = now;
			_thrust.publish(thrust);
			_torque.publish(torque);
		}

		_sent = _received = 0;
		_applied = {};
	}

	void feedback(QuadRateLoop::Sample &sample)
	{
		actuator_motors_s motors{};

		if (_sent && _received != _sent && _motors.copy(&motors) && motors.timestamp_sample == _sent
		    && _sent < sample.time_us) {
			ActuatorVector values{};

			for (int i = 0; i < 4; ++i) {
				values(i) = std::isfinite(motors.control[i]) ? motors.control[i] : 0.f;
			}

			setActuatorSetpoint(values);
			const auto applied = getAllocatedControl();
			_applied.realized = matrix::Vector3d{double(applied(ROLL)) / rp, -double(applied(PITCH)) / rp, -double(applied(YAW)) / yaw};
			_applied.collective = fmax(0., -100. * double(applied(THRUST_Z)));
			_received = _sent;
		}

		sample.applied = _applied;
	}

private:
	static constexpr double rp = 1.4142135623730951 / 90.;
	static constexpr double yaw = .5 / 90.;
	ActuatorEffectivenessRotors _rotors;
	ActuatorEffectiveness::EffectivenessMatrix _matrix{};
	QuadRateLoop::Applied _applied{};
	uint64_t _sent{}, _received{};
	uORB::Publication<vehicle_torque_setpoint_s> _torque{ORB_ID(vehicle_torque_setpoint)};
	uORB::Publication<vehicle_thrust_setpoint_s> _thrust{ORB_ID(vehicle_thrust_setpoint)};
	uORB::Subscription _motors{ORB_ID(actuator_motors)};
};
}
