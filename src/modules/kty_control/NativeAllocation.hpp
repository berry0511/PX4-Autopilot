#pragma once

#include "QuadRateLoop.hpp"
#include <lib/ringbuffer/TimestampedRingBuffer.hpp>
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
	// The allocator may finish after a newer demand was sent. Match the
	// exact sample, not the nearest older entry (a skipped tick was not sent).
	struct FeedbackWindow {
		struct Stamp { uint64_t time_us{}; };
		TimestampedRingBuffer<Stamp, 4> sent;
		uint64_t received{};

		void reset()
		{
			sent.reset();
			received = 0;
		}

		bool accept(uint64_t stamp, uint64_t observer_time)
		{
			if (stamp <= received || stamp >= observer_time) { return false; }

			uint8_t idx = sent.get_newest_index();

			for (int i = 0; i < sent.entries(); ++i) {
				if (sent[idx].time_us == stamp) {
					received = stamp;
					return true;
				}

				idx = sent.prev(idx);
			}

			return false;
		}
	};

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

	bool publish(const QuadRateLoop::Command &trace, uint64_t now)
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

		_window.sent.push({trace.allocation_time});
		return true;
	}

	void clear(uint64_t now)
	{
		if (!_window.sent.empty()) {
			vehicle_thrust_setpoint_s thrust{};
			vehicle_torque_setpoint_s torque{};
			thrust.timestamp = torque.timestamp = now;
			_thrust.publish(thrust);
			_torque.publish(torque);
		}

		_window.reset();
		_applied = {};
	}

	void feedback(QuadRateLoop::Sample &sample)
	{
		actuator_motors_s motors{};

		if (!_window.sent.empty() && _motors.copy(&motors)
		    && _window.accept(motors.timestamp_sample, sample.time_us)) {
			ActuatorVector values{};

			for (int i = 0; i < 4; ++i) {
				values(i) = std::isfinite(motors.control[i]) ? motors.control[i] : 0.f;
			}

			setActuatorSetpoint(values);
			const auto applied = getAllocatedControl();
			_applied.realized = matrix::Vector3d{double(applied(ROLL)) / rp, -double(applied(PITCH)) / rp, -double(applied(YAW)) / yaw};
			_applied.collective = fmax(0., -100. * double(applied(THRUST_Z)));
		}

		sample.applied = _applied;
	}

private:
	static constexpr double rp = 1.4142135623730951 / 90.;
	static constexpr double yaw = .5 / 90.;
	ActuatorEffectivenessRotors _rotors;
	ActuatorEffectiveness::EffectivenessMatrix _matrix{};
	QuadRateLoop::Applied _applied{};
	FeedbackWindow _window{};
	uORB::Publication<vehicle_torque_setpoint_s> _torque{ORB_ID(vehicle_torque_setpoint)};
	uORB::Publication<vehicle_thrust_setpoint_s> _thrust{ORB_ID(vehicle_thrust_setpoint)};
	uORB::Subscription _motors{ORB_ID(actuator_motors)};
};
}
