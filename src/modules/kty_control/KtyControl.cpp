#include <lib/kty/Timing.hpp>
#include "ImuGrid.hpp"
#include "MotorSession.hpp"
#include "NativeAllocation.hpp"
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/trajectory_setpoint.h>
#include <uORB/topics/input_rc.h>
#include <uORB/topics/parameter_update.h>
#include <parameters/param.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <drivers/drv_hrt.h>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/Publication.hpp>
#include <uORB/topics/kty_control_history.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/debug_array.h>
#include <uORB/topics/kty_takeoff_cancel.h>
#include <uORB/topics/kty_flight_state.h>
#include <uORB/topics/sensor_gps.h>
#include <uORB/topics/mission_result.h>
#if defined(KTY_SITL_RECEIPTS)
#include <uORB/topics/kty_control_receipt.h>
#endif

// KTY Quad X. Commander owns arming. One output session, rate loop and setpoint publisher across pilot modes.
class KtyControl final : public ModuleBase, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;
	KtyControl() : ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::INS2) {}

	static int spawn(int argc, char **)
	{
		if (argc != 1) { return PX4_ERROR; }

		auto *p = new KtyControl;

		if (!p) { return PX4_ERROR; }

		desc.object.store(p);
		desc.task_id = task_id_is_work_queue;

		p->_flight_state.advertise();
		if (!p->_history.registerCallback()) {
			desc.object.store(nullptr);
			desc.task_id = -1;
			delete p;
			return PX4_ERROR;
		}

		p->ScheduleNow();
		return PX4_OK;
	}

	static int usage(const char *)
	{
		PRINT_MODULE_USAGE_NAME("kty_control", "controller");
		PRINT_MODULE_USAGE_COMMAND("start");
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return 0;
	}

	static int unknown(int, char **) { return PX4_ERROR; }

	int print_status() override
	{
		PX4_INFO("KTY Quad X; RC attitude/height/position output. ESO samples %u, status %u", unsigned(_count.load()), unsigned(_status.load()));
		PX4_INFO("rejected tuples %u, timing %u", _rejected.load(), _timing.load());
		PX4_INFO("vertical intent publish failures %u", _intent_errors.load());
		PX4_INFO("setpoint pairs %u, revocations %u", _frames.load(), _revoked.load());
		return PX4_OK;
	}

private:
	using Modes = kty::PilotModes;
	using Guidance = Modes::Guidance;
	using Status = vehicle_status_s;

	void reportFlight(uint64_t now, uint64_t sample)
	{
		kty_flight_state_s state{};
		state.timestamp = now;
		state.timestamp_sample = sample;
		state.airborne = sample && _trace.flight.airborne;
		_flight_state.publish(state);
	}

	// Read only at startup or on parameter changes, not at sensor rate.
	static bool quadConfigured()
	{
		const struct { const char *name; int32_t value; } expected[] {
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
			{"SYS_AUTOSTART", 4001}, {"SIM_GZ_EN", 1}, {"CA_ROTOR_COUNT", 4}, {"CA_AIRFRAME", 0},
			{"SIM_GZ_EC_FUNC1", 101}, {"SIM_GZ_EC_FUNC2", 102}, {"SIM_GZ_EC_FUNC3", 103}, {"SIM_GZ_EC_FUNC4", 104}
#elif defined(KTY_H743_SIH) || defined(KTY_H743_HITL)
#if defined(KTY_H743_HITL)
			{"SYS_AUTOSTART", 1001}, {"SYS_HITL", 1}, {"IMU_INTEG_RATE", 250}, {"HIL_ACT_REV", 0},
#else
			{"SYS_AUTOSTART", 1100}, {"SYS_HITL", 2}, {"SIH_VEHICLE_TYPE", 0},
#endif
			{"CA_ROTOR_COUNT", 4}, {"CA_AIRFRAME", 0},
			{"HIL_ACT_FUNC1", 101}, {"HIL_ACT_FUNC2", 102}, {"HIL_ACT_FUNC3", 103}, {"HIL_ACT_FUNC4", 104}
#else
			{"SYS_AUTOSTART", 4001}, {"CA_ROTOR_COUNT", 4}, {"CA_AIRFRAME", 0},
			{"PWM_MAIN_REV", 0}, {"PWM_MAIN_TIM0", -4}, {"DSHOT_3D_ENABLE", 0},
			{"PWM_MAIN_FUNC1", 103}, {"PWM_MAIN_FUNC2", 102}, {"PWM_MAIN_FUNC3", 104},
			{"PWM_MAIN_FUNC4", 101}, {"PWM_MAIN_FUNC5", 0}, {"PWM_MAIN_FUNC6", 0},
			{"PWM_MAIN_FUNC7", 0}, {"PWM_MAIN_FUNC8", 0}, {"PWM_MAIN_FUNC9", 0}, {"PWM_MAIN_FUNC10", 0}
#endif
		};

		for (auto &item : expected) {
			int32_t actual{};
			if (param_get(param_find(item.name), &actual) != PX4_OK || actual != item.value) { return false; }
		}

#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
		return true;
#else
		float factor{};
#if defined(KTY_H743_SIH) || defined(KTY_H743_HITL)
		return param_get(param_find("THR_MDL_FAC"), &factor) == PX4_OK && fabsf(factor) <= FLT_EPSILON;
#else
		float minimum{};
		return param_get(param_find("THR_MDL_FAC"), &factor) == PX4_OK && fabsf(factor) <= FLT_EPSILON
		       && param_get(param_find("DSHOT_MIN"), &minimum) == PX4_OK && minimum >= 0.f && minimum <= .055f;
#endif
#endif
	}

	// The native land detector latches the last descent command. Mirror
	// only assisted/automatic Z, never synthesize a descent to force landing.
	void publishVerticalIntent(uint64_t now, float down)
	{
		const bool valid = PX4_ISFINITE(down);

		if (!valid && !_intent_stamp) { return; }

		if (valid && _intent_stamp && now - _intent_stamp < 20000
		    && !(down < _intent_down || down > _intent_down)) { return; }

		// The shared topic belongs to the external source after handover.
		vehicle_status_s status{};

		if (_vehicle.copy(&status) && (status.accepts_offboard_setpoints
					       || status.nav_state == vehicle_status_s::NAVIGATION_STATE_OFFBOARD)) {
			_intent_stamp = 0;
			return;
		}

		trajectory_setpoint_s msg{now, {NAN, NAN, NAN}, {NAN, NAN, down},
			{NAN, NAN, NAN}, {NAN, NAN, NAN}, NAN, NAN};

		if (!_trajectory.publish(msg)) {
			_intent_errors.fetch_add(1);

			// One bounded retry, including on exit. Do not turn a reporting
			// failure into motor revocation or record a failed write as sent.
			if (!_trajectory.publish(msg)) {
				_intent_errors.fetch_add(1);
				return;
			}
		}

		_intent_stamp = valid ? now : 0;
		_intent_down = down;
	}

	void stop(uint64_t now)
	{
		if (_driving) {
			_revoked.fetch_add(1);
			reportFlight(now, 0);
		}

		_driving = false;
		_sent = 0;
		_native.clear(now);
		publishVerticalIntent(now, NAN);
	}

	void output(unsigned code, uint64_t now)
	{
		if ((code && !_session.keepPending(code, false)) || _trace.flight.crash || (_driving && now - _sent > 10000)) {
			if (_session.epoch) { recordFailure(code ? code : 13, false); }
			_session.revoke();
		}

		if (!_session.epoch) {
			stop(now);
			return;
		}

		if (_mode == Modes::Mode::Stabilized) { publishVerticalIntent(now, NAN); }

		const auto sample = _trace.allocation_time;
		// Publish at the configured control cadence. No history backfill.
		if (!sample || sample < _first_live || sample <= _sent || sample > now
		    || now - sample > kty::ImuGrid::max_age) {
			if (!_driving) { stop(now); }

			return;
		}

		// Do not publish a stale decision if an arming/mode change raced the computation.
		if (_armed.updated() || _vehicle.updated()) {
			vehicle_status_s v{};
			actuator_armed_s a{};
			if (!_vehicle.copy(&v) || !_armed.copy(&a) || v.nav_state != _nav_state
			    || v.armed_time != _session.epoch || !a.armed || a.kill || a.lockdown || a.termination
			    || a.in_esc_calibration_mode || v.arming_state != Status::ARMING_STATE_ARMED) {
				return;
			}
		}

		if (!_native.publish(_trace, now)) {
			_session.revoke();
			stop(now);
			return;
		}

		_sent = sample;
		_driving = true;
		_frames.fetch_add(1);
		reportFlight(hrt_absolute_time(), sample);
#if defined(KTY_SITL_RECEIPTS)
		kty_control_receipt_s receipt{};
		receipt.timestamp = hrt_absolute_time();
		receipt.marker_timestamp = now;
		receipt.sequence = _frames.load();
		receipt.imu = _h.imu;
		receipt.attitude = _h.attitude;
		receipt.local = _h.local;
		_receipts.publish(receipt);
#endif

		if (_mode != Modes::Mode::Stabilized) { publishVerticalIntent(now, _modes.allocationDown()); }
	}

	void clear(bool keep_pending = false)
	{
		if (!keep_pending) { _session.revoke(); }
		_trace = {};
		_grid.clear();
		_position_entry = 0;
		_active = false;
		_modes.clear();
	}

	static bool receiverValid(const input_rc_s &rc, const manual_control_setpoint_s &m, uint64_t now)
	{
		return !rc.rc_failsafe && !rc.rc_lost && rc.channel_count >= 4
		       && (rc.input_source == input_rc_s::RC_INPUT_SOURCE_PX4FMU_SBUS
			   || rc.input_source == input_rc_s::RC_INPUT_SOURCE_PX4FMU_CRSF
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
			   || rc.input_source == input_rc_s::RC_INPUT_SOURCE_MAVLINK
#endif
			  )
		       && rc.timestamp_last_signal >= m.timestamp_sample && now - rc.timestamp_last_signal <= 250000;
	}

	// A queued wake can outlive the history entry consumed by the previous
	// Run. Recheck interlocks on a copy: only a new tuple can arm or drive.
	bool canWaitForHistory()
	{
		if (!_active && _session.ground_seen && !_session.epoch) { return true; }
		if (!_active || _status.load() || !_configured || _trace.flight.crash) { return false; }

		vehicle_status_s v{};
		actuator_armed_s armed{};
		manual_control_setpoint_s m{};
		input_rc_s rc{};

		if (!_vehicle.copy(&v) || !_armed.copy(&armed)) { return false; }
		const bool automatic = kty::MotorSession::automatic(v.nav_state);
		if (!automatic && (!_manual.copy(&m) || !_receiver.copy(&rc) || rc.input_source != _source
		    || !(fabsf(m.roll) <= 1.f && fabsf(m.pitch) <= 1.f && fabsf(m.yaw) <= 1.f))) { return false; }

		const uint64_t now = hrt_absolute_time();
		return now < _watchdog && (!_driving || now - _sent <= 10000)
		       && (automatic || (receiverValid(rc, m, now) && m.timestamp_sample <= now))
		       && _session.canWait(now, v, armed, m);
	}

	// Capture before clearing the pending arm edge. A periodic diagnostic
	// sample alone cannot reconstruct which two intervals failed.
	void recordFailure(unsigned code, bool gap)
	{
		if (_first_failure) { return; }

		_first_failure = code;
		_failure_time = hrt_absolute_time();
		_failure_kind = code == 8 ? (gap ? 5u : 1u + unsigned(_grid.fault())) : 0u;
		_failure_gyro = _h.imu.timestamp_sample;
		_failure_accel = _h.accel_end;
		_failure_gdt = _h.imu.delta_angle_dt;
		_failure_adt = _h.imu.delta_velocity_dt;
	}

	void Run() override
	{
		if (should_exit()) {
			_history.unregisterCallback();
			stop(hrt_absolute_time());
			ScheduleClear();
			exit_and_cleanup(desc);
			return;
		}

		const uint64_t wake = hrt_absolute_time();
		parameter_update_s update{};

		if (_params.update(&update) || !_checked) {
			float timeout{};
			if (param_get(param_find("MIS_TAKEOFF_ALT"), &_height) != PX4_OK) { _height = NAN; }
			_configured = quadConfigured() && _native.configure() && param_get(param_find("COM_RC_LOSS_T"), &timeout) == PX4_OK
				      && timeout > 0.f && timeout <= 1000.f;
			_session.manual_timeout_us = _configured ? static_cast<uint64_t>(timeout * 1.e6f) : 0;
			_checked = true;
		}
		unsigned code = 1;

		// Coalesced callbacks can leave the oldest entry permanently behind.
		// Consume only actual pairs. Never extend their freshness window.
		for (unsigned i = 0; i < kty_control_history_s::ORB_QUEUE_LENGTH && _history.update(&_h); ++i) {
			const auto generation = _history.get_last_generation();
			const bool gap = _have_generation && generation != _generation + 1u;
			_generation = generation;
			_have_generation = true;
			const bool eligible = _session.epoch || _session.ready;
			code = gap ? 8 : process();

			if (code) {
				if (eligible || _session.epoch || _session.ready) { recordFailure(code, gap); }
				clear(_session.keepPending(code, gap));
				_rejected.fetch_add(1);
				if (code == 8) {
					_timing.fetch_add(1);

					if (gap) {
						++_queue_gaps;

					} else {
						++_grid_faults[unsigned(_grid.fault())];
					}

				} else if (code == 4) {
					++_pilot_rejects;

				} else if (code == 2) {
					++_pair_rejects;
				}
			}
		}

		if (code == 1) {
			if (wake < _watchdog && canWaitForHistory()) { ScheduleAt(_watchdog); return; }

			if (_session.epoch || _session.ready) { recordFailure(code, false); }
			clear();
		}

		if (_history.updated()) { ScheduleNow(); }
		if (!code && _active && hrt_elapsed_time(&_last_bin) > kty::ImuGrid::max_age) { code = 12; }
		if (!code && _h.historical && _session.epoch) {
			// No publication from backlog; the original watchdog deadline still applies.
			if (_watchdog > hrt_absolute_time() && canWaitForHistory()) { ScheduleAt(_watchdog); return; }
			code = 12;
		}

		_status.store(code);
		const uint64_t now = hrt_absolute_time();

		output(code, now);

		// Empty wakes cannot move the watchdog. The platform bin age
		// constrains new results, not arrival of the next IMU pair.
		_watchdog = wake + 4 * kty::Timing::period_us;

		if (_driving && _sent + 10001 < _watchdog) { _watchdog = _sent + 10001; }

		ScheduleAt(_watchdog);

		if (now - _log >= 1000000) {
			_log = now;
			debug_array_s d{};
			d.timestamp = now;
			d.id = 743;
#if defined(KTY_H743_HITL)
			memcpy(d.name, "KTY_HITL", 9);
			d.data[21] = _configured ? 1.f : 0.f;
			d.data[22] = 2.f; // virtual motor range protocol
#else
			memcpy(d.name, "KTY_ESO", 8);
#endif
			d.data[23] = _session.ready ? 1.f : 0.f;
			d.data[24] = _session.epoch ? 1.f : 0.f;
			d.data[25] = float(_first_failure);

			if (_first_failure) {
				// Split whole seconds and microseconds: no float timestamp rounding.
				d.data[26] = float(_failure_kind);
				d.data[27] = float(_failure_time / 1000000);
				d.data[28] = float(_failure_time % 1000000);
				d.data[29] = float(_failure_gyro / 1000000);
				d.data[30] = float(_failure_gyro % 1000000);
				d.data[31] = float(_failure_accel / 1000000);
				d.data[32] = float(_failure_accel % 1000000);
				d.data[33] = float(_failure_gdt);
				d.data[34] = float(_failure_adt);
			}

			d.data[35] = float(_h.accel_end == _h.imu.timestamp_sample && _h.imu.timestamp_sample != 0);
			d.data[36] = 1.f; // paired IMU diagnostics present
			d.data[0] = float(code);
			d.data[1] = float(_count.load());
			d.data[2] = float(_h.imu.delta_angle_dt);
			d.data[3] = float(_mode);
			d.data[9] = float(_rejected.load());
			d.data[10] = float(_timing.load());
			d.data[11] = float(_h.imu.delta_velocity_dt);
			d.data[12] = float(_pilot_rejects);
			d.data[13] = float(_pair_rejects);
			d.data[14] = float(_queue_gaps);
			d.data[19] = float(_frames.load());
			d.data[20] = float(_revoked.load());

			for (unsigned i = 0; i < 4; ++i) { d.data[15 + i] = float(_grid_faults[i]); }

			if (!code && _active) {
				for (unsigned i = 0; i < 3; ++i) {
					d.data[4 + i] = float(_trace.axes[i].disturbance);
				}

				d.data[7] = float(_trace.vertical.acceleration);
				d.data[8] = float(_trace.vertical.hover);
			}

			_debug.publish(d);
		}
	}

	unsigned process()
	{
		const auto &a = _h.attitude;
		const auto &l = _h.local;
		const auto &imu = _h.imu;
		const uint64_t stamp = a.timestamp_sample;

		// A publisher can preempt any copy. Date all freshness checks after
		// the reads, including the history age and the first live output.
		vehicle_status_s v{};
		manual_control_setpoint_s m{};
		actuator_armed_s armed{};
		input_rc_s rc{};

		if (!_vehicle.copy(&v) || !_armed.copy(&armed)) { return 3; }
		// Hold the first fault through disarm so a short session is visible
		// even when the next 1 Hz diagnostic falls after the disarm edge.
		if (armed.armed && v.armed_time && v.armed_time != _failure_arm) {
			_failure_arm = v.armed_time;
			_first_failure = 0;
		}

		const bool automatic = kty::MotorSession::automatic(v.nav_state);
		const bool have_input = automatic || (_manual.copy(&m) && m.valid && _receiver.copy(&rc)
					&& fabsf(m.roll) <= 1.f && fabsf(m.pitch) <= 1.f && fabsf(m.yaw) <= 1.f
					&& fabsf(m.throttle) <= 1.f);

		const uint64_t now = hrt_absolute_time();

		if (!stamp || stamp != l.timestamp_sample || stamp != imu.timestamp_sample
		    || stamp > _h.timestamp || _h.timestamp > now || now - stamp > kty::ImuGrid::max_age
		    || !_h.accel_end || _h.accel_end > imu.timestamp || imu.timestamp > _h.timestamp
		    || !imu.gyro_device_id || !imu.accel_device_id) { return 2; }

		if (imu.delta_angle_clipping || imu.delta_velocity_clipping || !l.heading_good_for_control) { return 9; }

		if (!v.timestamp || v.timestamp > now || now - v.timestamp > 1500000) { return 3; }

		_nav_state = v.nav_state;
		const auto previous_mode = _mode;
		const auto previous_guidance = _guidance;

		_guidance = Guidance::Pilot;
		switch (v.nav_state) {
		case Status::NAVIGATION_STATE_AUTO_TAKEOFF:
			_takeoff_entry = v.nav_state_timestamp;
			if (!(_height >= .5f && _height <= 5.f)) { return 5; }
			_mode = Modes::Mode::Position;
			_guidance = Guidance::Takeoff;
			break;
		case Status::NAVIGATION_STATE_AUTO_LOITER:
			_mode = Modes::Mode::Position;
			_guidance = Guidance::Hold;
			if (previous_guidance == Guidance::Takeoff) {
				// Navigator finishes within NAV_MC_ALT_RAD. Only an explicit
				// HOLD brakes immediately; retain a completed takeoff's goal.
				mission_result_s result{};
				_finish_takeoff = _mission.copy(&result) && result.finished && !result.failure
						  && result.timestamp >= _takeoff_entry && result.timestamp <= v.nav_state_timestamp;
			} else if (previous_guidance != Guidance::Hold) {
				_finish_takeoff = false;
			}
			break;
		case Status::NAVIGATION_STATE_AUTO_LAND:
			_mode = Modes::Mode::Position;
			_guidance = Guidance::Land;
			break;
		case vehicle_status_s::NAVIGATION_STATE_STAB: _mode = Modes::Mode::Stabilized; break;
		case vehicle_status_s::NAVIGATION_STATE_ALTCTL: _mode = Modes::Mode::Altitude; break;
		case vehicle_status_s::NAVIGATION_STATE_POSCTL: _mode = Modes::Mode::Position; break;
		default: return 5;
		}

		if (_reset != a.quat_reset_counter
		    || (previous_mode == _mode && _mode == Modes::Mode::Position && _xy != l.xy_reset_counter)
		    || (previous_mode != Modes::Mode::Stabilized && _mode != Modes::Mode::Stabilized && _z != l.z_reset_counter)
		    || _gyro != imu.gyro_device_id || _accel != imu.accel_device_id
		    || _gc != imu.gyro_calibration_count || _ac != imu.accel_calibration_count) {
			clear();
			_gc = imu.gyro_calibration_count;
			_ac = imu.accel_calibration_count;
			_reset = a.quat_reset_counter;
			_gyro = imu.gyro_device_id;
			_accel = imu.accel_device_id;
		}

		// Keep the previous counters current even for inactive axes.
		_xy = l.xy_reset_counter;
		_z = l.z_reset_counter;
		// Record the sensor identity even on a cold start without an RC.
		// A true device/reset change on the arm edge still invalidates standby.
		const bool standby = !armed.armed && !v.armed_time && v.arming_state == Status::ARMING_STATE_DISARMED;
		if (!have_input) {
			clear();
			if (!standby) { return 4; }
		}

		if (standby) {
			_session.observeGround(v, armed);
			if (!have_input) { return 0; }
		}

		if (!automatic && (!m.timestamp_sample || m.timestamp_sample > now
		    || now - m.timestamp_sample >= _session.manual_timeout_us)) { return 4; }

		matrix::Quatd q{a.q[0], a.q[1], a.q[2], a.q[3]};

		if (!q.isAllFinite() || fabs(q.norm_squared() - 1.) > .001) { return 6; }

		q.normalize();
		const Modes::Nav nav{l.x, l.y, l.vx, l.vy, l.z, l.vz, l.az, l.xy_valid && l.v_xy_valid, l.z_valid && l.v_z_valid && PX4_ISFINITE(l.az)};

		if (_mode != Modes::Mode::Stabilized && !nav.z) { return 10; }
		if (_mode == Modes::Mode::Position && !nav.xy) { return 11; }

		Modes::Pilot pilot{m.roll, m.pitch, m.yaw, m.throttle};

		const bool had_epoch = _session.epoch != 0;
		const bool receiver = automatic || receiverValid(rc, m, now);
		// Only enter automatic flight on a fresh GPS measurement. Once in
		// flight the estimator owns validity, including loss and recovery.
		if (automatic && !_session.epoch) {
			sensor_gps_s gps{};
			if (!_gps.copy(&gps)) { return 11; }
			const auto gps_now = hrt_absolute_time();
			if (!gps.timestamp || gps.timestamp > gps_now || gps_now - gps.timestamp > 250000
			    || gps.fix_type < 3 || !gps.vel_ned_valid || gps.satellites_used < 5
			    || !l.ref_timestamp || !(l.eph > 0.f && l.evh > 0.f) || !PX4_ISFINITE(l.eph)
			    || !PX4_ISFINITE(l.evh)) { return 11; }
		}

		if (_guidance == Guidance::Takeoff && armed.armed && v.armed_time) {
			kty_takeoff_cancel_s request{};
			if (_cancel_sub.update(&request) && request.armed_time == v.armed_time
			    && request.timestamp >= v.armed_time && request.timestamp <= hrt_absolute_time()) {
				_cancelled_arm = v.armed_time;
				PX4_INFO("takeoff cancelled before lift");
			}
			if (_cancelled_arm == v.armed_time) { _guidance = Guidance::Cancel; }
		}

		if (!receiver || !_configured || (!automatic && _source && _source != rc.input_source)) {
			_session.revoke();
		}
		if (!automatic) { _source = rc.input_source; }

		const bool drive = receiver && _configured && _session.allow(now, v, armed, m);

		if (!had_epoch && drive) { _first_live = now; }

		// Require a new neutral sample after any ground mode change.
		// Never convert an existing climb request to launch or half thrust.
		if (!drive || _trace.flight.airborne) {
			_neutral_after = 0;
		} else if (!automatic && (previous_mode != _mode || previous_guidance != Guidance::Pilot)) {
			_neutral_after = now;
		}

		if (_neutral_after && m.timestamp_sample >= _neutral_after && kty::MotorSession::safe(v, m)) {
			_neutral_after = 0;
		}

		if (!drive || _neutral_after) { pilot = {0., 0., 0., _mode == Modes::Mode::Stabilized ? -1. : 0.}; }

		// Date the Altitude -> Position upgrade to its first accepted
		// sensor tuple. Missing XY before that edge is not a current loss.
		if (_mode != Modes::Mode::Position) {
			_position_entry = 0;
		} else if (_active && previous_mode == Modes::Mode::Altitude) {
			_position_entry = stamp;
		}

		return _grid.push(imu, _h.accel_end, {q, nav}, now, [&](const kty::ImuGrid::Bin &bin) {
			return observe(bin, pilot);
		});
	}

	bool observe(const kty::ImuGrid::Bin &bin, const Modes::Pilot &pilot)
	{
		const auto &q = bin.pose.q;
		const auto aligned = matrix::Quatd{matrix::Euler<double>{0., 0., M_PI / 2.}}
				     * matrix::Quatd{q(0), q(1), -q(2), -q(3)};
		const double yaw = 2. * atan2(aligned(3), aligned(0));
		kty::QuadRateLoop::Sample s{};
		s.time_us = bin.end;
		s.observer_only = _h.historical || hrt_elapsed_time(&bin.end) > kty::ImuGrid::max_age;
		s.stopped = !_session.epoch || bin.end < _first_live;
		s.tilt = matrix::Quatd{matrix::Euler<double>{0., 0., -yaw}} * aligned;
		s.idle = _guidance == Guidance::Pilot && !s.stopped && Modes::idleStick(_mode == Modes::Mode::Stabilized, pilot.throttle);
		s.cosine = 1. - 2. * (q(1) * q(1) + q(2) * q(2));
		s.gyro = matrix::Vector3d{bin.angle(0), -bin.angle(1), -bin.angle(2)} * kty::Timing::observer_hz;
		const auto &dv = bin.velocity;
		s.up_acceleration = (-double(kty::Timing::observer_hz) * q.rotateVector(dv)(2) - 9.80665) * 100.;
		_native.feedback(s);
		if (!_modes.step(_mode, pilot, bin.pose.nav, s, yaw, _trace, _position_entry, _guidance, double(_height) * 100., _finish_takeoff)) { return false; }

		_count.fetch_add(1);
		_last_bin = bin.end;
		_active = true;
		return true;
	}

	kty::MotorSession _session{};
	Guidance _guidance{};
	float _height{};
	unsigned _first_failure{}, _failure_kind{};
	uint64_t _failure_arm{}, _failure_time{}, _failure_gyro{}, _failure_accel{};
	uint32_t _failure_gdt{}, _failure_adt{};
	uint8_t _nav_state{};
	uint64_t _cancelled_arm{};
	uORB::Subscription _cancel_sub{ORB_ID(kty_takeoff_cancel)};
	uORB::Publication<kty_flight_state_s> _flight_state{ORB_ID(kty_flight_state)};
	uORB::Subscription _gps{ORB_ID(sensor_gps)};
	uORB::Subscription _mission{ORB_ID(mission_result)};
	uint64_t _takeoff_entry{};
	bool _finish_takeoff{};
#if defined(KTY_SITL_RECEIPTS)
	uORB::Publication<kty_control_receipt_s> _receipts{ORB_ID(kty_control_receipt)};
#endif
	uORB::Subscription _receiver{ORB_ID(input_rc)};
	uORB::Subscription _params{ORB_ID(parameter_update)};
	bool _configured{}, _checked{};
	uint8_t _source{};
	uORB::Subscription _armed{ORB_ID(actuator_armed)};
	kty::NativeAllocation _native;
	uORB::Publication<trajectory_setpoint_s> _trajectory{ORB_ID(trajectory_setpoint)};
	px4::atomic<unsigned> _intent_errors{0};
	uint64_t _intent_stamp{};
	float _intent_down{};
	px4::atomic<unsigned> _frames{0}, _revoked{0};
	uint64_t _sent{}, _first_live{}, _watchdog{};
	uint64_t _neutral_after{};
	bool _driving{};
	kty::ImuGrid _grid{};
	uint64_t _last_bin{}, _position_entry{};
	bool _active{}, _have_generation{};
	uint32_t _generation{};
	uint8_t _gc{}, _ac{};
	px4::atomic<unsigned> _rejected{0}, _timing{0};
	uORB::SubscriptionCallbackWorkItem _history{this, ORB_ID(kty_control_history)};
	uORB::Subscription _vehicle{ORB_ID(vehicle_status)};
	uORB::Subscription _manual{ORB_ID(manual_control_setpoint)};
	uORB::Publication<debug_array_s> _debug{ORB_ID(debug_array)};
	kty_control_history_s _h{};
	kty::QuadRateLoop::Trace _trace{};
	Modes _modes{};
	Modes::Mode _mode{};
	px4::atomic<unsigned> _count{0}, _status{1};
	uint64_t _log{};
	uint32_t _pilot_rejects{}, _pair_rejects{}, _queue_gaps{}, _grid_faults[4]{};
	uint32_t _gyro{}, _accel{};
	uint8_t _reset{}, _xy{}, _z{};
};

ModuleBase::Descriptor KtyControl::desc{spawn, unknown, usage};

extern "C" __EXPORT int kty_control_main(int argc, char *argv[])
{
	return ModuleBase::main(KtyControl::desc, argc, argv);
}
