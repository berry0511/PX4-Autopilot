/****************************************************************************
 *
 *   Copyright (c) 2023 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *	notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *	notice, this list of conditions and the following disclaimer in
 *	the documentation and/or other materials provided with the
 *	distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *	used to endorse or promote products derived from this software
 *	without specific prior written permission.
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

#include "GZMixingInterfaceESC.hpp"
#include <cstdlib>
#include <cstring>

bool GZMixingInterfaceESC::init(const std::string &model_name)
{

#if defined(CONFIG_MODULES_KTY_CONTROL)
	const char *bench = std::getenv("PX4_KTY_X500_BENCH");
	_bench = bench && std::strcmp(bench, "1") == 0;
	const char *stop = std::getenv("PX4_KTY_X500_STOP");

	if (stop && std::strcmp(stop, "1") == 0) {
		_mixing_output.bindKtyStop();
		_stop_only = true;
		_bench = false;

	} else if (const char *flight = std::getenv("PX4_KTY_X500_FLIGHT"); flight && !strcmp(flight, "1")) {
		_flight = true;
		_revoked = _bench || model_name.rfind("x500_", 0) != 0;
		_bench = false;

	} else if (_bench) {
		// No normal motor setpoints: only the platform's disarmed actuator test.
		_mixing_output.bindKtyStop();
	}

#endif
	// ESC feedback: /x500/command/motor_speed
	std::string motor_speed_topic = "/" + model_name + "/command/motor_speed";

	if (!_node.Subscribe(motor_speed_topic, &GZMixingInterfaceESC::motorSpeedCallback, this)) {
		PX4_ERR("failed to subscribe to %s", motor_speed_topic.c_str());
		return false;
	}

	// output eg /X500/command/motor_speed
	std::string actuator_topic = "/" + model_name + "/command/motor_speed";
	_actuators_pub = _node.Advertise<gz::msgs::Actuators>(actuator_topic);

	if (!_actuators_pub.Valid()) {
		PX4_ERR("failed to advertise %s", actuator_topic.c_str());
		return false;
	}

	_esc_status_pub.advertise();

	pthread_mutex_init(&_node_mutex, nullptr);

	ScheduleNow();

	return true;
}

#if defined(CONFIG_MODULES_KTY_CONTROL)
bool GZMixingInterfaceESC::flightAllowed(const float *outputs, unsigned count)
{
	const auto now = hrt_absolute_time();
	const auto &armed = _mixing_output.armed();
	actuator_motors_s frame{};
	vehicle_local_position_s nav{};
	vehicle_status_s status{};

	bool ok = !_revoked && count == 4 && armed.armed && !armed.lockdown && !armed.kill && !armed.termination
		  && !armed.in_esc_calibration_mode && now - armed.timestamp <= 750000 && !_mixing_output.isActuatorTestRunning()
		  && _status.copy(&status) && now - status.timestamp <= 750000 && !status.failsafe && !status.gcs_connection_lost
		  && status.arming_state == vehicle_status_s::ARMING_STATE_ARMED
		  && (status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF
		      || (_driving && status.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER))
		  && _local.copy(&nav) && now - nav.timestamp_sample <= 10000 && nav.xy_valid && nav.z_valid
		  && nav.v_xy_valid && nav.v_z_valid && nav.heading_good_for_control && _motors.copy(&frame) && frame.timestamp_sample
		  && now - frame.timestamp_sample <= 10000 && frame.timestamp_sample <= frame.timestamp && frame.timestamp <= now;

	for (unsigned i = 0; ok && i < 4; ++i) {
		ok = static_cast<int>(_mixing_output.outputFunction(i)) == static_cast<int>(OutputFunction::Motor1) + int(i)
		     && frame.control[i] >= 0.f && frame.control[i] <= 1.f && outputs[i] >= 0.f && outputs[i] <= 1000.f;
	}

	if (_driving && !ok && !_revoked) {
		_revoked = true;
		PX4_WARN("x500 ESC revoked");
	}

	_driving = ok;
	return ok;
}

bool GZMixingInterfaceESC::benchAllowed(const float *outputs, unsigned count)
{
	if (!_mixing_output.isActuatorTestRunning()) {
		_bench_blocked = false;
		_bench_start = 0;
		_bench_motor = -1;
		return false;
	}

	const hrt_abstime now = hrt_absolute_time();
	const auto &armed = _mixing_output.armed();
	vehicle_local_position_s nav{};

	if (!_bench_start) {
		_bench_start = now;
	}

	// Independent of the requested test timeout. No auto-resume after loss.
	if (_bench_blocked || count != 4 || !now || now - _bench_start >= 750000
	    || !armed.timestamp || now - armed.timestamp > 750000 || armed.armed || armed.lockdown
	    || armed.kill || armed.termination || armed.in_esc_calibration_mode
	    || !_local.copy(&nav) || !nav.timestamp_sample || now - nav.timestamp_sample > 5000
	    || !nav.xy_valid || !nav.v_xy_valid || !nav.z_valid || !nav.v_z_valid) {
		_bench_blocked = true;
		return false;
	}

	int selected = -1;

	for (int i = 0; i < 4; ++i) {
		if (static_cast<int>(_mixing_output.outputFunction(i)) != static_cast<int>(OutputFunction::Motor1) + i
		    || !(outputs[i] >= 0.f && outputs[i] <= 250.f) || (outputs[i] > 0.f && selected >= 0)) {
			_bench_blocked = true;
			return false;
		}

		if (outputs[i] > 0.f) {
			selected = i;
		}
	}

	if (_bench_motor >= 0 && selected != _bench_motor) {
		_bench_blocked = true;
		return false;
	}

	_bench_motor = selected;
	return selected >= 0;
}
#endif

bool GZMixingInterfaceESC::updateOutputs(float outputs[MAX_ACTUATORS], unsigned num_outputs, unsigned num_control_groups_updated)
{
	unsigned active_output_count = 0;

	for (unsigned i = 0; i < num_outputs; i++) {
		if (_mixing_output.isFunctionSet(i)) {
			active_output_count++;

		} else {
			break;
		}
	}

#if defined(CONFIG_MODULES_KTY_CONTROL)
	const bool inhibit = _stop_only || (_flight && !flightAllowed(outputs, active_output_count))
			     || (_bench && !benchAllowed(outputs, active_output_count));

	if (inhibit) {
		// Emit an explicit four-channel stop even if the mapping disappears.
		active_output_count = 4;
	}

#endif

	if (active_output_count > 0) {
		gz::msgs::Actuators rotor_velocity_message;

		auto *vel = rotor_velocity_message.mutable_velocity();
		vel->Clear();
		vel->Reserve(active_output_count);

		for (unsigned i = 0; i < active_output_count; ++i) {
#if defined(CONFIG_MODULES_KTY_CONTROL)
			// Also exclude actuator-test overrides and nonzero failsafe mappings.
			if (inhibit) {
				vel->Add(0.);
				continue;
			}

#endif
			vel->Add(static_cast<double>(outputs[i]));
		}

		if (_actuators_pub.Valid()) {
			return _actuators_pub.Publish(rotor_velocity_message);
		}
	}

	return false;
}

void GZMixingInterfaceESC::Run()
{
	pthread_mutex_lock(&_node_mutex);
	_mixing_output.update();
	_mixing_output.updateSubscriptions(false);
#if defined(CONFIG_MODULES_KTY_CONTROL)

	if (_bench || _flight) {
		// Enforce timeouts even if the controller stops publishing.
		ScheduleDelayed(2500);
	}

#endif
	pthread_mutex_unlock(&_node_mutex);
}

void GZMixingInterfaceESC::motorSpeedCallback(const gz::msgs::Actuators &actuators)
{
	if (hrt_absolute_time() == 0) {
		return;
	}

	pthread_mutex_lock(&_node_mutex);

	esc_status_s esc_status{};
	int limited_escs = math::min(actuators.velocity_size(), (int)esc_status_s::CONNECTED_ESC_MAX);
	esc_status.esc_count = limited_escs;

	for (int i = 0; i < limited_escs; i++) {
		esc_status.esc[i].timestamp = hrt_absolute_time();
		esc_status.esc[i].esc_rpm = actuators.velocity(i);
		esc_status.esc[i].esc_temperature = 50.f; // arbitrary, fixed ESC temperature
		esc_status.esc_online_flags |= 1 << i;
		esc_status.esc[i].actuator_function = (uint8_t)_mixing_output.outputFunction(i);

		// This is a race condition with the failure detector, for smaller models it always resolves before
		// the failure detector runs, but for larger models (with more than 8 ESCs) the failure detector
		// can run before the velocity of some escs is set > 0. To mitigate this, if one esc has a velocity > 0,
		// we assume all escs are armed.
		if (actuators.velocity(i) > 0) {
			esc_status.esc_armed_flags = (1 << limited_escs) - 1;
		}
	}

	if (esc_status.esc_count > 0) {
		esc_status.timestamp = hrt_absolute_time();
		_esc_status_pub.publish(esc_status);
	}

	pthread_mutex_unlock(&_node_mutex);
}
