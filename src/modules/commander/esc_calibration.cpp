/****************************************************************************
 *
 *   Copyright (c) 2015-2017 PX4 Development Team. All rights reserved.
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
 * @file esc_calibration.cpp
 *
 * Definition of esc calibration
 *
 * @author Roman Bapst <roman@px4.io>
 */

#include "esc_calibration.h"
#include "calibration_messages.h"
#include "calibration_routines.h"

#include <drivers/drv_hrt.h>
#include <drivers/drv_pwm_output.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/time.h>
#include <systemlib/mavlink_log.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/actuator_test.h>
#if defined(CONFIG_MODULES_KTY_CONTROL)
#include <uORB/topics/actuator_armed.h>
#if defined(CONFIG_DRIVERS_PWM_OUT) && defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
#include <board_config.h>
#include <px4_arch/io_timer.h>
#endif
#endif
#include <parameters/param.h>

using namespace time_literals;

bool check_battery_disconnected(orb_advert_t *mavlink_log_pub)
{
	uORB::SubscriptionData<battery_status_s> battery_status_sub{ORB_ID(battery_status)};
	battery_status_sub.update();

	const bool recent_battery_measurement = hrt_absolute_time() < (battery_status_sub.get().timestamp + 1_s);

	if (recent_battery_measurement && battery_status_sub.get().connected) {
		calibration_log_critical(mavlink_log_pub, CAL_QGC_FAILED_MSG, "Disconnect battery and try again");
		return false;

	} else {
		return true;
	}
}

#if defined(CONFIG_MODULES_KTY_CONTROL)
// Publishing actuator_test is not an acknowledgement from a PWM driver.
// Check the live timer allocation, not just the configured protocol. An
// optional compare-register readback is not proof of the physical waveform.
bool kty_pwm_calibration_available(uint16_t expected)
{
#if defined(CONFIG_DRIVERS_PWM_OUT) && defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
	unsigned motors = 0;

	for (unsigned i = 0; i < DIRECT_PWM_OUTPUT_CHANNELS; ++i) {
		char name[17];
		snprintf(name, sizeof(name), "PWM_MAIN_FUNC%u", i + 1);
		int32_t function = 0;

		if (param_get(param_find(name), &function) != PX4_OK) { return false; }

		if (function < actuator_test_s::FUNCTION_MOTOR1
		    || function >= actuator_test_s::FUNCTION_MOTOR1 + actuator_test_s::MAX_NUM_MOTORS) { continue; }

		const int motor = function - actuator_test_s::FUNCTION_MOTOR1;

		const int mode = io_timer_get_channel_mode(i);

		if ((mode != IOTimerChanMode_PWMOut && mode != IOTimerChanMode_OneShot)
		    || (expected && up_pwm_servo_get(i) != expected)) {
			return false;
		}

		motors |= 1u << motor;
	}

	// All four KTY motor functions must have a live PWM/OneShot output.
	return motors == 0xf;
#else
	(void)expected;
	return false;
#endif
}
#endif

static bool set_motor_actuators(uORB::Publication<actuator_test_s> &publisher, float value, bool release_control)
{
	bool authorized = true;
	actuator_test_s actuator_test{};
	actuator_test.timestamp = hrt_absolute_time();
#if defined(CONFIG_MODULES_KTY_CONTROL)
	// Date the request BEFORE checking permission. A concurrent revocation
	// also invalidates an unread test at the mixer's authorization barrier.
	uORB::Subscription armed_sub{ORB_ID(actuator_armed)};
	actuator_armed_s armed{};
	authorized = armed_sub.copy(&armed) && armed.in_esc_calibration_mode && !armed.armed && !armed.kill
		     && !armed.lockdown && !armed.termination && !armed.force_motor_stop
		     && actuator_test.timestamp > armed.authorization_timestamp;

	// Always release, even after revocation during the low phase.
	if (!authorized && !release_control) {
		return false;
	}

#endif
	actuator_test.value = value;
	actuator_test.action = release_control ? actuator_test_s::ACTION_RELEASE_CONTROL : actuator_test_s::ACTION_DO_CONTROL;
#if defined(CONFIG_MODULES_KTY_CONTROL)
	actuator_test.timeout_ms = 10000; // bound the high (6 + 3 s) and low (5 s) phases
#else
	actuator_test.timeout_ms = 0;
#endif

	for (int i = 0; i < actuator_test_s::MAX_NUM_MOTORS; ++i) {
		actuator_test.function = actuator_test_s::FUNCTION_MOTOR1 + i;
#if defined(CONFIG_MODULES_KTY_CONTROL)
		if (!publisher.publish(actuator_test)) {
			authorized = false;

			if (!release_control) { break; }
		}

#else
		publisher.publish(actuator_test);
#endif
	}

	return authorized;
}

int do_esc_calibration(orb_advert_t *mavlink_log_pub)
{
	// 1 Initialization
	bool calibration_failed = false;

	uORB::Publication<actuator_test_s> actuator_test_pub{ORB_ID(actuator_test)};
	// since we publish multiple at once, make sure the output driver subscribes before we publish
	actuator_test_pub.advertise();

	uORB::SubscriptionData<battery_status_s> battery_status_sub{ORB_ID(battery_status)};
	battery_status_sub.update();
	const bool battery_connected_before_calibration = battery_status_sub.get().connected;
	const float current_before_calibration = battery_status_sub.get().current_a;

	calibration_log_info(mavlink_log_pub, CAL_QGC_STARTED_MSG, "esc");

	px4_usleep(10_ms);

	// 2 Set motors to high
	bool output_ok = set_motor_actuators(actuator_test_pub, 1.f, false);

#if defined(CONFIG_MODULES_KTY_CONTROL)
	if (output_ok) {
		// Allow the native 500 ms output ramp plus two 50 ms cycles.
		const hrt_abstime deadline = hrt_absolute_time() + 600_ms;

		do {
			px4_usleep(5_ms);
			output_ok = kty_pwm_calibration_available(2000);
		} while (!output_ok && hrt_absolute_time() < deadline);
	}

#endif
	if (output_ok) {
		calibration_log_info(mavlink_log_pub, "[cal] Connect battery now");
	}

	hrt_abstime timeout_start = hrt_absolute_time();

#if defined(CONFIG_MODULES_KTY_CONTROL)
	bool connection_observed = false;
#endif

	// 3 Wait for user to connect power
	while (output_ok) {
		hrt_abstime now = hrt_absolute_time();
#if defined(CONFIG_MODULES_KTY_CONTROL)
		const bool new_battery = battery_status_sub.update();
#else
		battery_status_sub.update();
#endif

		if (now > (timeout_start + 1_s) && (battery_status_sub.get().current_a > current_before_calibration + 1.f)) {
			// Safety termination, current rises immediately, user didn't unplug power before
			calibration_failed = true;
			break;
		}

		if (!battery_connected_before_calibration && battery_status_sub.get().connected) {
#if defined(CONFIG_MODULES_KTY_CONTROL)
			const auto stamp = battery_status_sub.get().timestamp;
			connection_observed = new_battery && stamp > timeout_start && stamp <= now && now <= timeout_start + 6_s;

			if (connection_observed) { break; }

#else
			// Battery connection detected we can go to the next step immediately
			break;
#endif
		}

		if (now > (timeout_start + 6_s)) {
			// Timeout, we continue since maybe the battery cannot be detected properly
			// If we abort here and the ESCs are infact connected and started calibrating
			// they will measure the disarmed value as the lower limit instead of the fixed 1000us
			break;
		}

		px4_usleep(50_ms);
	}

#if defined(CONFIG_MODULES_KTY_CONTROL)
	// A stale connection sample cannot confirm either endpoint. This
	// affects reporting only; always retain the low and release sequence.
	auto still_connected = [&]() {
		if (!battery_status_sub.update()) { return false; }

		const auto &battery = battery_status_sub.get();
		const hrt_abstime now = hrt_absolute_time();
		return battery.connected && battery.timestamp > timeout_start
		       && battery.timestamp <= now && now - battery.timestamp < 1_s;
	};
#endif

	// 4 Wait for ESCs to measure high signal
	if (output_ok && !calibration_failed) {
#if defined(CONFIG_MODULES_KTY_CONTROL)
		// Keep both native endpoint phases even without battery sensing:
		// an undetected ESC must not learn the disarmed pulse as its low.
		if (connection_observed) {
			calibration_log_info(mavlink_log_pub, "[cal] Battery connected");
		}
#else
		calibration_log_info(mavlink_log_pub, "[cal] Battery connected");
#endif
		px4_usleep(3_s);
#if defined(CONFIG_MODULES_KTY_CONTROL)
		connection_observed = connection_observed && still_connected();
#endif
	}

	// 5 Set motors to low
	if (output_ok && !calibration_failed) {
		output_ok = set_motor_actuators(actuator_test_pub, 0.f, false);
	}

	// 6 Wait for ESCs to measure low signal
	if (output_ok && !calibration_failed) {
		px4_usleep(5_s);
#if defined(CONFIG_MODULES_KTY_CONTROL)
		output_ok = kty_pwm_calibration_available(1000);
		connection_observed = connection_observed && still_connected();
#endif
	}

	// 7 release control
	const bool release_ok = set_motor_actuators(actuator_test_pub, 0.f, true);

	// 8 Report
	if (!output_ok || !release_ok) {
		calibration_log_critical(mavlink_log_pub, CAL_QGC_FAILED_MSG, "ESC calibration output interrupted");
		return PX4_ERROR;
	}

#if defined(CONFIG_MODULES_KTY_CONTROL)
	if (!connection_observed) {
		calibration_log_critical(mavlink_log_pub, CAL_QGC_FAILED_MSG, "ESC calibration unconfirmed: battery status");
		return PX4_ERROR;
	}

#endif
	if (calibration_failed) {
		calibration_log_critical(mavlink_log_pub, CAL_QGC_FAILED_MSG, "Timeout waiting for battery");
		return PX4_ERROR;

	} else {
		calibration_log_info(mavlink_log_pub, CAL_QGC_DONE_MSG, "esc");
		return PX4_OK;
	}
}
