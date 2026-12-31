/****************************************************************************
 *
 *   Copyright (c) 2021-2022 PX4 Development Team. All rights reserved.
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

#pragma once

#include "FunctionProviderBase.hpp"

#include <uORB/topics/actuator_motors.h>
#if defined(CONFIG_MODULES_KTY_CONTROL)
#include <lib/kty/CurveReceipt.hpp>
#include <lib/kty/MotorCurve.hpp>
#include <lib/kty/MotorDeadline.hpp>
#endif

/**
 * Functions: Motor1 ... MotorMax
 */
class FunctionMotors : public FunctionProviderBase
{
public:
	static_assert(actuator_motors_s::NUM_CONTROLS == (int)OutputFunction::MotorMax - (int)OutputFunction::Motor1 + 1,
		      "Unexpected num motors");

	static_assert(actuator_motors_s::ACTUATOR_FUNCTION_MOTOR1 == (int)OutputFunction::Motor1, "Unexpected motor idx");

	FunctionMotors(const Context &context) :
		_topic(&context.work_item, ORB_ID(actuator_motors)),
		_thrust_factor(context.thrust_factor)
	{
		for (int i = 0; i < actuator_motors_s::NUM_CONTROLS; ++i) {
			_data.control[i] = NAN;
		}
	}

	static FunctionProviderBase *allocate(const Context &context) { return new FunctionMotors(context); }

	void update() override
	{
#if defined(CONFIG_MODULES_KTY_CONTROL)
		_converted = false;
		// Collection may trail the output callback. Check the prior
		// generation before replacing it, as well as the incoming one.
		collectStop();
#endif

		if (_topic.update(&_data)) {
#if defined(CONFIG_MODULES_KTY_CONTROL)
			// An isolated stopped motor after authorization is not a
			// request to cut all others. Only a complete, current frame
			// may open a new authorization interval in the first place.
			const auto now = hrt_absolute_time();
			_source = _data.timestamp_sample <= _data.timestamp && _data.timestamp <= now ? _data.timestamp_sample : 0;

			_pending_stop = 0;

			if (_source > _complete && !kty::MotorDeadline::expired(_source, now) && kty::validMotorGroup(_data)) {
				_complete = _source;

			} else if (_source > _complete && _complete && !kty::MotorDeadline::expired(_source, now)) {
				const int count = kty::confirmedMotorCount().load();

				if (count > 1 && count <= actuator_motors_s::NUM_CONTROLS && KtyAllocationSnapshot::latestColumns() == count) {
					for (int i = 0; i < count; ++i) {
						if (std::isnan(_data.control[i])) { _pending_stop |= 1u << i; }
					}

					collectStop();
				}
			}

			const float factor = _thrust_factor;
			_curve.begin(_source, _data.timestamp, _topic.get_last_generation(), factor);
			_converted = true;
			updateValues(_data.reversible_flags, factor, _data.control, actuator_motors_s::NUM_CONTROLS);
#else
			updateValues(_data.reversible_flags, _thrust_factor, _data.control, actuator_motors_s::NUM_CONTROLS);
#endif
		}
	}

#if defined(CONFIG_MODULES_KTY_CONTROL)
	void recordOutput(uint64_t mapping, unsigned mask, bool usable, bool success)
	{
		_curve.finish(_converted, mapping, mask, usable, success, hrt_absolute_time());
		_converted = false;
	}

	hrt_abstime completeMotorSample(hrt_abstime edge) const override
	{
		return _complete > edge && _anchor > edge && _stopped > _complete ? _stopped : _complete;
	}
#endif

	float value(OutputFunction func) override { return _data.control[(int)func - (int)OutputFunction::Motor1]; }

#if defined(CONFIG_DRIVERS_UAVCANNODE)
	bool allowPrearmControl() const override { return true; }
#else
	bool allowPrearmControl() const override { return false; }
#endif

	uORB::SubscriptionCallbackWorkItem *subscriptionCallback() override { return &_topic; }

	bool getLatestSampleTimestamp(hrt_abstime &t) const override
	{
#if defined(CONFIG_MODULES_KTY_CONTROL)
		t = _source;
#else
		t = _data.timestamp_sample;
#endif
		return t != 0;
	}

	static inline void updateValues(uint32_t reversible, float thrust_factor, float *values, int num_values)
	{
		if (thrust_factor > FLT_EPSILON && thrust_factor <= 1.f) {
			// thrust factor
			//  rel_thrust = factor * x^2 + (1-factor) * x,
			const float a = thrust_factor;
			const float b = (1.f - thrust_factor);

			// don't recompute for all values (ax^2+bx+c=0)
			const float tmp1 = b / (2.f * a);
			const float tmp2 = b * b / (4.f * a * a);

			for (int i = 0; i < num_values; ++i) {

				const float control = values[i];

				if (PX4_ISFINITE(control)) {
					if (control > FLT_EPSILON) {
						values[i] = -tmp1 + sqrtf(tmp2 + (control / a));

					} else if (control < -FLT_EPSILON) {
						values[i] =  tmp1 - sqrtf(tmp2 - (control / a));

					}
				}
			}
		}

		for (int i = 0; i < num_values; ++i) {
			if ((reversible & (1u << i)) == 0) {
				if (values[i] < -FLT_EPSILON) {
					values[i] = NAN;

				} else {
					// remap from [0, 1] to [-1, 1]
					values[i] = values[i] * 2.f - 1.f;
				}
			}
		}
	}

	bool reversible(OutputFunction func) const override { return _data.reversible_flags & (1u << ((int)func - (int)OutputFunction::Motor1)); }

private:
	uORB::SubscriptionCallbackWorkItem _topic;
	actuator_motors_s _data{};
	const float &_thrust_factor;
#if defined(CONFIG_MODULES_KTY_CONTROL)
	kty::CurveReceipt _curve;
	bool _converted{};

	void collectStop()
	{
		if (!_pending_stop) { return; }

		const auto anchor = kty::MotorDeadline::anchor(_topic.get_last_generation(), _data.timestamp, _source, _pending_stop);

		if (anchor && _source > _stopped) {
			_stopped = _source;
			_anchor = anchor;
			_pending_stop = 0;
		}
	}

	hrt_abstime _complete{}, _source{}, _anchor{}, _stopped{};
	unsigned _pending_stop{};
#endif
};
