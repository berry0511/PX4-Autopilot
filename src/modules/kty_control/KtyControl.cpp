#include <lib/kty/Timing.hpp>
#include "PilotModes.hpp"
#include "RpmModel.hpp"
#include <uORB/topics/kty_rpm_model.h>
#include "FlightDiagnostics.hpp"
#include "../kty_estimator/PvtInput.hpp"
#include <motion_planning/PositionSmoothing.hpp>
#include <uORB/topics/position_setpoint_triplet.h>
#include <uORB/topics/navigator_status.h>
#include "../flight_mode_manager/tasks/FlightTask/LandingSpeed.hpp"
#include <uORB/topics/home_position.h>
#include "LandingIdle.hpp"
#include "LandingBounds.hpp"
#include "PowerSchedule.hpp"
#if defined(KTY_CYCLE_TRACE)
#include "CycleTrace.hpp"
namespace kty { CycleTrace cycle_trace; }
#endif
#include "HorizontalDisturbance.hpp"
#include "Oscillation.hpp"
#include <systemlib/mavlink_log.h>
#include <px4_platform_common/px4_work_queue/WorkItemSingleShot.hpp>
#include <uORB/topics/battery_status.h>
#include <uORB/topics/vehicle_air_data.h>
#include <uORB/topics/sensor_baro.h>
#include "ObserverClock.hpp"
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/vehicle_control_mode.h>
#include "NativeAllocation.hpp"
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/trajectory_setpoint.h>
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
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/debug_array.h>
#include <uORB/topics/kty_flight_state.h>
#include <uORB/topics/kty_pilot_status.h>
#include <uORB/topics/mission_result.h>
#if defined(KTY_SITL_RECEIPTS)
#include <uORB/topics/kty_control_receipt.h>
#include "SitlLandingProbe.hpp"
#endif

// KTY Quad X. Commander owns arming. One rate loop and setpoint publisher across pilot modes.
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

		// Keep the allocation matrix work on INS2, not the NSH stack.
		// Do not report startup success for an unsupported power profile.
		{
			px4::WorkItemSingleShot init(*p, [](void *arg) {
				auto &control = *static_cast<KtyControl *>(arg);
				control._initialized = control._native.configure();
			}, p);
			// Both attachments are immutable until this startup block exits.
			if (p->hasWorkQueue() && init.hasWorkQueue()) {
				init.ScheduleNow();
				init.wait();
			} else {
				PX4_ERR("INS2 initialization unavailable");
			}
		}

		if (!p->_initialized) {
			PX4_ERR("check power model, curve, KTY_B_* and KTY_VREF");
			delete p;
			return PX4_ERROR;
		}

		desc.object.store(p);
		desc.task_id = task_id_is_work_queue;

		p->_flight_state.advertise();
		p->_pilot_status.advertise();
		if (!p->_armed.registerCallback()
#ifdef CONFIG_ARCH_BOARD_PX4_SITL
		    || !p->_history.registerCallback()
#endif
		   ) {
			p->_armed.unregisterCallback();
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
		const auto &b = _native.baseGain();
		PX4_INFO("%s base b R/P/Y %.3f %.3f %.3f, reference voltage %.2f V (0=off)",
			 _native.physicalModel() ? "physical" : "reference", b(0), b(1), b(2), double(_native.referenceVoltage()));
		PX4_INFO("rejected tuples %u, timing %u", _rejected.load(), _timing.load());
		PX4_INFO("vertical intent publish failures %u", _intent_errors.load());
		PX4_INFO("setpoint pairs %u, output clears %u", _frames.load(), _clears.load());
		PX4_INFO("inactive zero pairs %u, failures %u, target %u Hz", _zeros.load(), _zero_errors.load(), kty::Timing::control_hz);
		PX4_INFO("peak us: gyro to history %u, history to read %u, observer to commit %u",
			 _sensor_peak.load(), _read_peak.load(), _compute_peak.load());
		PX4_INFO("peak batch %u, skipped ramp %u, airborne %u", _batch_peak.load(), _skipped.load(), _air_skipped.load());
		return PX4_OK;
	}

private:
	static void peak(px4::atomic<unsigned> &counter, uint64_t value)
	{
		// Single writer on INS2, concurrent status readers.
		if (value > counter.load() && value <= UINT32_MAX) { counter.store(unsigned(value)); }
	}

	using Modes = kty::PilotModes;
	using Guidance = Modes::Guidance;
	using Status = vehicle_status_s;

	// Presentation only. Neither PX4 landing nor an idle release can
	// create a new MAX lift transition. A zero-sample withdrawal is not
	// an observation that MAX returned to ground.
	void reportFlight(uint64_t now, uint64_t sample)
	{
		kty_flight_state_s state{};
		state.timestamp = now;
		state.timestamp_sample = sample;
		state.airborne = sample && _trace.flight.airborne;
		state.landing_idle = _landing.active(_arm_time);

		if (sample) {
			vehicle_land_detected_s land{};

			if (!state.airborne || state.landing_idle) {
				_lift_confirmed = false;

			} else if (!_reported_airborne) {
				_lift_confirmed = true;
				_seen_unlanded = false;
			}

			if (_lift_confirmed && _land.copy(&land) && land.timestamp > _arm_time
			    && land.timestamp <= now && now - land.timestamp <= 1250000) {
				if (!land.landed) {
					_seen_unlanded = true;

				} else if (_seen_unlanded) {
					_lift_confirmed = false;
				}
			}

			_reported_airborne = state.airborne;
			state.lift_confirmed = _lift_confirmed;

			if (!_lift_confirmed) {
				_lift_time = 0;

			} else if (!_lift_time) {
				_lift_time = sample;
			}

			state.lift_time = _lift_time;
		}

		if (_flight_state.publish(state)) { _standby_stamp = 0; }
#if defined(KTY_SITL_RECEIPTS)
		if (sample) { _landing_probe.flight(state); }
#endif
	}

	// PX4 owns arming, mode selection and motor authority. Never latch a
	// second permission. Read the current platform state again at publish.
	bool running(const Status &v)
	{
		actuator_armed_s a{};
		vehicle_control_mode_s mode{};
		return _armed.copy(&a) && _control_mode.copy(&mode)
		       && mode.flag_armed && mode.flag_control_rates_enabled && mode.flag_control_allocation_enabled
		       && v.arming_state == Status::ARMING_STATE_ARMED && a.armed
		       && !a.force_motor_stop && !a.kill && !a.lockdown && !a.termination && !a.in_esc_calibration_mode;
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

	// Low-rate I/O after publication, never on the commit deadline.
	void updatePower(uint64_t now)
	{
		if (now - _power.last < 20000) { return; }

		battery_status_s b{};
		if (_battery.copy(&b)) {
			const unsigned source = b.connected && b.id && !b.faults ? (unsigned(b.source) << 8) | b.id : 0;
			_power.battery(now, b.timestamp, source, _arm_time != 0, b.voltage_v);
		}

		vehicle_air_data_s air{};
		float temperature = NAN;
		if (_air.copy(&air) && air.baro_device_id && air.timestamp_sample && air.timestamp_sample <= now
		    && now - air.timestamp_sample <= 250000) {
			for (auto &sub : _baros) {
				sensor_baro_s raw{};
				if (!sub.copy(&raw) || raw.device_id != air.baro_device_id) { continue; }

				// The native gz pressure bridge reports a synthetic 15 C
				// until a fresh airspeed temperature is available.
				constexpr uint32_t gz_pressure_id = 6619404;
				if (raw.device_id == gz_pressure_id && air.temperature_source != 2) { break; }

				if (raw.timestamp_sample
				    && raw.timestamp_sample <= now && now - raw.timestamp_sample <= 250000
				    && raw.temperature >= -60.f && raw.temperature <= 100.f) {
					temperature = raw.temperature;
					break;
				}
			}
		}

		_power.baroEpoch(now, PX4_ISFINITE(temperature) ? air.baro_device_id : 0, air.calibration_count);
		const float pressure = air.baro_pressure_pa >= 20000.f && air.baro_pressure_pa <= 120000.f ? air.baro_pressure_pa : NAN;
		_power.update(now, _arm_time != 0, _native.referenceVoltage(), pressure, temperature);
	}

	void diagnoseGrowth(uint64_t sample)
	{
		for (int i = 0; i < 3; ++i) {
			if (_growth[i].update(sample, _h.rate_frd[i], float(_trace.request(i))) && !(_warnings & (1u << i))) {
				_warnings |= 1u << i;
				mavlink_log_warning(&_warning_log, "KTY: growing %s oscillation", i == 0 ? "roll" : (i == 1 ? "pitch" : "yaw"));
			}
		}
	}

	void stop(uint64_t now)
	{
		_diagnostics.endWindow();
		_mission_brake = false;
		_sent_hold = false;
		_landing.interrupt();
		if (_driving) {
			for (auto &axis : _growth) { axis = {}; }
			_clears.fetch_add(1);
			reportFlight(now, 0);
		}

		_wind.reset();
		_hole_pending = false;
		_resume_sample = 0;
		_resume_retried = false;
		_landing.blind_entry = _landing.blind_not_landed = 0;
		_driving = false;
		_ramp_sequence = false;
		_skipped_once = false;
		// An observer-only tick must never resurrect a rejected demand.
		_trace.allocation_time = 0;
		_modes.discardCommand();
		_native.clear(now);
		publishVerticalIntent(now, NAN);
	}

	// The zero-output timer may not be due, and a rejected observation
	// can invalidate a previously published standby receipt mid-cycle.
	void withdrawStandby()
	{
		if (!_standby_stamp) { return; }

		kty_flight_state_s revoked{};
		revoked.timestamp = hrt_absolute_time();
		_withdraw_pending = !_flight_state.publish(revoked);

		if (!_withdraw_pending) { _standby_stamp = 0; }
	}

	// Keep the native torque -> allocator -> mixer callbacks alive even
	// before navigation or RC is available. This does not create a flight sample.
	void zeroOutput(uint64_t now)
	{
		if (_running || _driving) {
			_next_zero = 0;
			return;
		}

		if (now < _next_zero) { return; }

		Status v{};
		vehicle_control_mode_s mode{};
		actuator_armed_s a{};

		// Keep the zero pair fresh during RC kill, including after disarm.
		// Preserve the normal ownership checks; never invent an IMU receipt.
		if (!_vehicle.copy(&v)
		    || v.accepts_offboard_setpoints || v.nav_state == Status::NAVIGATION_STATE_OFFBOARD
		    || !_control_mode.copy(&mode) || mode.flag_control_offboard_enabled
		    || !mode.flag_control_allocation_enabled || !_armed.copy(&a)
		    || a.lockdown || a.termination || a.in_esc_calibration_mode
		    || (!a.kill && (v.arming_state != Status::ARMING_STATE_DISARMED || mode.flag_armed || a.armed))) {
			_next_zero = 0;
			return;
		}

		const auto observer = _configured && _native.readyAt(_ready_sample) ? _ready_sample : 0;
		if (_native.publishZero(now, observer)) {
			_zeros.fetch_add(1);

			// A timed zero pair keeps the allocator alive even before the
			// estimator is ready. Only a successful observer step proves that
			// the controller itself has consumed a coherent sensor tuple.
			if (!a.armed && !a.kill && !_arm_time) {
				kty_flight_state_s state{};
				state.timestamp = now;
				state.observer_sample = observer;
				if (_flight_state.publish(state)) {
					_standby_stamp = state.observer_sample;
					_withdraw_pending = false;
				}
			}
		} else {
			_zero_errors.fetch_add(1);
		}

		// Keep phase across early callbacks; skip missed slots rather than burst.
		constexpr uint64_t period = kty::Timing::period_us * kty::Timing::control_divisor;
		_next_zero = (_next_zero && now - _next_zero < period ? _next_zero : now) + period;
	}

	bool climbStillRequested()
	{
		manual_control_setpoint_s m{};
		return _manual.copy(&m) && m.valid && m.data_source == _source
		       && m.timestamp_sample >= _pilot_stamp && m.timestamp_sample <= hrt_absolute_time()
		       && fabsf(m.roll) <= 1.f && fabsf(m.pitch) <= 1.f && fabsf(m.yaw) <= 1.f
		       && double(m.throttle) > Modes::neutral && m.throttle <= 1.f;
	}

	// Reuse the existing progress bound even if no history arrives after
	// the isolated miss. No new sample is needed for this revocation.
	bool skipElapsed(uint64_t now) const
	{
		return now >= _sent + kty::ObserverClock::progress_limit;
	}

	void expireSkip(uint64_t now)
	{
		if (_skipped_once && skipElapsed(now)) { stop(now); }
	}

	bool landingIdle(kty::LandingIdle &candidate, const Status &v, uint64_t sample)
	{
		const bool selected = kty::LandingIdle::authorized(v.failsafe, v.nav_state_user_intention, v.nav_state);

		if (candidate.active(_arm_time)) {
			if (selected && !_queued && _guidance == Guidance::Takeoff) {
				candidate.release(_arm_time, sample, _pad_target);

			} else if (selected && !_queued && _guidance == Guidance::Pilot && _takeoff_stick) {
				candidate.release(_arm_time, sample, _pilot_stamp);
			}

			return candidate.active(_arm_time);
		}

		if (v.nav_state == Status::NAVIGATION_STATE_DESCEND && _guidance == Guidance::InertialDescend
		    && !_h.local.z_valid && !_h.local.v_z_valid) {
			vehicle_land_detected_s report{};
			return !_queued && _land.copy(&report)
			       && candidate.blindTouchdown(sample, _arm_time, v.takeoff_time, v.nav_state_timestamp,
						report, _trace.flight.airborne || candidate.continuing(_arm_time,
								v.takeoff_time, v.nav_state_timestamp, _sent),
						_trace.throttle, matrix::Vector3f(_h.rate_frd).norm());
		}

		if (v.nav_state != Status::NAVIGATION_STATE_DESCEND) { candidate.blind_entry = candidate.blind_not_landed = 0; }
		const bool route_land = v.nav_state == Status::NAVIGATION_STATE_AUTO_RTL && _guidance == Guidance::RouteLand;

		if (!v.takeoff_time || v.takeoff_time <= _arm_time || (!selected && !route_land)) {
			candidate.interrupt();
			return false;
		}

		vehicle_land_detected_s land{};
		_land.copy(&land);
		uint64_t descent_sample = 0;

		if (land.ground_contact && _h.local.v_z_valid && _h.local.z_valid && !_queued) {
			if (_guidance == Guidance::Pilot && _mode != Modes::Mode::Stabilized) {
				manual_control_setpoint_s m{};
				if (_manual.copy(&m) && m.data_source == _source && m.timestamp_sample == _pilot_stamp
				    && m.timestamp_sample >= _arm_time && kty::LandingIdle::lowStick(m, hrt_absolute_time(), _manual_timeout_us)) {
					descent_sample = m.timestamp_sample;
				}

			} else if (route_land || (v.nav_state == Status::NAVIGATION_STATE_AUTO_LAND && _guidance == Guidance::Land)) {
				if (_modes.allocationDown() > 0.f) { descent_sample = sample; }
			}
		}

		const bool hold = selected && !_queued && v.nav_state == Status::NAVIGATION_STATE_AUTO_LOITER
				  && _guidance == Guidance::Route && _h.local.v_z_valid && _h.local.z_valid
				  && _triplet.current.type == position_setpoint_s::SETPOINT_TYPE_LOITER
				  && _triplet.current.timestamp >= v.nav_state_timestamp
				  && _triplet.current.timestamp - v.nav_state_timestamp < 100000;
		return candidate.update(sample, _arm_time, v.takeoff_time, v.nav_state, land, _trace.flight.airborne,
				       descent_sample, _trace.throttle, _h.local.vz, matrix::Vector3f(_h.rate_frd).norm(),
				       hold ? v.nav_state_timestamp : 0);
	}

	// A mission activation may be seen only at the output-side recheck.
	// Track its exit even if the next observer tick is already in Loiter.
	void observeMission(const Status &v)
	{
		const bool mission = v.nav_state == Status::NAVIGATION_STATE_AUTO_MISSION;

		if (mission && !_saw_mission) {
			_mission_brake = true;

		} else if (_saw_mission && !mission) {
			_mission_boundary = v.nav_state_timestamp;
		}

		_saw_mission = mission;
	}

	static bool pilotState(uint8_t nav)
	{
		return nav == Status::NAVIGATION_STATE_STAB || nav == Status::NAVIGATION_STATE_ALTCTL
		       || nav == Status::NAVIGATION_STATE_POSCTL;
	}

	// Only discard a crossed pilot calculation. Never publish it as a
	// command for the new mode or renew the previous commit timestamp.
	bool crossedPilot(const Status &v, uint64_t now)
	{
		return pilotState(_nav_state) && pilotState(v.nav_state) && _driving && _sent
		       && _trace.flight.airborne && !_h.historical && !_skipped_once && !_resume_sample
		       && !_ramp_sequence && !_landing.active(_arm_time) && !v.accepts_offboard_setpoints
		       && _clock.valid(now) && !overdue(now);
	}

	bool missionHandover(const Status &v, uint64_t now)
	{
		const auto mission = Status::NAVIGATION_STATE_AUTO_MISSION;
		const auto other = v.nav_state == mission ? _nav_state : v.nav_state;
		const bool reactivated = v.nav_state == _nav_state && v.nav_state_timestamp != _nav_activation;
		if ((!reactivated && v.nav_state != mission && _nav_state != mission)
		    || (other != Status::NAVIGATION_STATE_AUTO_RTL && other != Status::NAVIGATION_STATE_AUTO_LOITER && other != mission)) {
			return false;
		}

		actuator_armed_s auth{};
		return _driving && _advanced && _trace.flight.airborne && !_h.historical
		       && !_skipped_once && !_resume_sample && !_ramp_sequence && !_landing.active(_arm_time)
		       && _mode == Modes::Mode::Position && !v.accepts_offboard_setpoints
		       && _armed.copy(&auth) && auth.armed_time == _arm_time && auth.authorization_timestamp
		       && auth.authorization_timestamp <= _sent && _clock.valid(now) && !overdue(now);
	}

	void output(unsigned code, uint64_t now)
	{
		const uint64_t evaluated = now;
		const auto stages = [&]() {
			return kty::FlightDiagnostics::Stages{_clock.tick(), _h.timestamp + _read_delay, _candidate_start,
							     evaluated, _generation, _fresh_history};
		};

		Status v{};

		if (code || !_running || !_vehicle.copy(&v) || !running(v)
		    || v.armed_time != _arm_time) {
			stop(now);
#if defined(KTY_CYCLE_TRACE)
			kty::cycle_trace.result(kty::CycleTrace::Result::Inactive);
#endif
			return;
		}

		observeMission(v);

		// A queued pair of transitions can restore the same mode before output.
		const bool reactivated = v.nav_state_timestamp != _nav_activation
					 && (_nav_state == Status::NAVIGATION_STATE_AUTO_RTL
					     || _nav_state == Status::NAVIGATION_STATE_AUTO_LOITER
					     || _nav_state == Status::NAVIGATION_STATE_AUTO_MISSION
					     || _nav_state == Status::NAVIGATION_STATE_AUTO_TAKEOFF);

		if (v.nav_state != _nav_state || reactivated) {
			if (crossedPilot(v, now)) {
				_modes.discardCommand();
				_trace.allocation_time = 0;
				_landing.interrupt();
				_diagnostics.endWindow();
#if defined(KTY_CYCLE_TRACE)
				kty::cycle_trace.result(kty::CycleTrace::Result::PilotCross);
#endif
				return;
			}

			if (!missionHandover(v, now)) {
				stop(now);
#if defined(KTY_CYCLE_TRACE)
				kty::cycle_trace.result(kty::CycleTrace::Result::HandoverFailed);
#endif
				return;
			}

			// Only a common braking command can survive the switch. Drop
			// a crossed route result without renewing the previous sample.
			_landing.interrupt();

			if (reactivated) {
				_mission_boundary = v.nav_state_timestamp;
			}

			if (_guidance != Guidance::Hold || _finish_takeoff) {
				_modes.rejectCandidate(_sent_throttle);
				_trace.allocation_time = 0;
				_mission_brake = true;
#if defined(KTY_CYCLE_TRACE)
				kty::cycle_trace.result(kty::CycleTrace::Result::RouteCross);
#endif
				return;
			}
		}

		// Only the current result matters. An observer tick may have no new
		// command; never re-send an old one or compare its age to a new one.
		const auto sample = _clock.evidence();

		if (_skipped_once && (!_ramp_sequence || !climbStillRequested() || skipElapsed(hrt_absolute_time()))) {
			stop(now);
#if defined(KTY_CYCLE_TRACE)
			kty::cycle_trace.result(kty::CycleTrace::Result::SkipExpired);
#endif
			return;
		}

		if (!_advanced || !sample || sample <= _sent || _h.historical) {
#if defined(KTY_CYCLE_TRACE)
			kty::cycle_trace.result(kty::CycleTrace::Result::NoFreshInput);
#endif
			return;
		}

		if (_trace.allocation_time != _clock.tick()) {
			// Only an actual observer-only tick before the first demand
			// may renew standby evidence. Never echo a flight sample.
			if (!_sent && sample > _arm_time && sample <= now && _native.publishZero(now, sample)) {
				kty_flight_state_s state{};
				state.timestamp = now;
				state.observer_sample = sample;
				if (_flight_state.publish(state)) { _standby_stamp = 0; }
			}

#if defined(KTY_CYCLE_TRACE)
			kty::cycle_trace.result(kty::CycleTrace::Result::Observer);
#endif
			return;
		}

		_attempt = sample;

		if (_mode == Modes::Mode::Stabilized) { publishVerticalIntent(now, NAN); }

		auto candidate = _landing;
		const bool idle = landingIdle(candidate, v, sample);
		// Account for the complete envelope calculation in the final
		// observation-age check. Landing idle zeros all axes below.
		const auto bound = idle ? kty::NativeAllocation::Envelope{} : _native.boundRollPitch(_trace);
		now = hrt_absolute_time();

		if (_driving && overdue(now)) {
			recordFailure(8, false);
			_timing.fetch_add(1);
			++_grid_faults[3];
			stop(now);
			_modes.reanchor();
			_active = false;
#if defined(KTY_CYCLE_TRACE)
			kty::cycle_trace.result(kty::CycleTrace::Result::Overdue);
#endif
			return;
		}
		const bool expired = sample >= _arm_time && sample <= now && now - sample > kty::ObserverClock::max_age;
		const uint64_t compute = now - _candidate_start;
		peak(_compute_peak, compute);

		if (sample < _arm_time || sample > now || expired) {
			_landing.interrupt();
			++_commit_expired;
			// Finish the existing skip/withdrawal decision before packing timestamps.
			const auto record_rejection = [&]() {
				_diagnostics.rejected(_arm_time, now, _h.imu.timestamp_sample, _h.accel_end, _read_delay,
						      _candidate_start, sample < _arm_time ? 1u : (sample > now ? 2u : 3u),
						      _fresh_history, _commit_expired, stages());
			};

			if (!_first_failure) {
				_failure_age = sample <= now ? float(now - sample) : -1.f;
				_failure_compute = float(compute);
				_failure_read = float(_read_delay);
				recordFailure(12, false);
				_failure_kind = sample < _arm_time ? 1u : (sample > now ? 2u : 3u);
			}

			// Reject the computation, not the last successful publication.
			// Never renew its deadline, simulate actuator feedback or skip
			// a withdrawal. Reacquisition has its own bounded retry path.
			if (expired && _driving && !_resume_sample && !_skipped_once
			    && _trace.flight.airborne && v.takeoff_time >= _arm_time && v.takeoff_time <= _sent
			    && _sent_nav == v.nav_state && !skipElapsed(hrt_absolute_time())) {
				_modes.rejectCandidate(_sent_throttle);
				_trace.allocation_time = 0;
				_air_skipped.fetch_add(1);
				record_rejection();
#if defined(KTY_CYCLE_TRACE)
				kty::cycle_trace.result(kty::CycleTrace::Result::AirSkip);
#endif
				return;
			}

			// No publication, no fresh timestamp, no rollback of the divider.
			// Only a continuing ground climb may miss one commit. Stop on
			// the next miss or any loss of the original ramp context.
			if (expired && _driving && _ramp_sequence && !_skipped_once && !_trace.flight.airborne
			    && _sent_throttle > 0. && bound.published(_trace.throttle) >= _sent_throttle
			    && climbStillRequested() && !skipElapsed(hrt_absolute_time())) {
				_modes.rejectCandidate(_sent_throttle);
				_trace.allocation_time = 0;
				_skipped_once = true;
				_skipped.fetch_add(1);
				record_rejection();
#if defined(KTY_CYCLE_TRACE)
				kty::cycle_trace.result(kty::CycleTrace::Result::RampSkip);
#endif
				return;
			}

			stop(now);
			record_rejection();
#if defined(KTY_CYCLE_TRACE)
			kty::cycle_trace.result(sample < _arm_time ? kty::CycleTrace::Result::BeforeArm :
						sample > now ? kty::CycleTrace::Result::Future : kty::CycleTrace::Result::Expired);
#endif
			return;
		}

		if (idle) {
			_modes.resolveLandingIdle(_trace);
			_ramp_sequence = false;
		}

		const bool published = _native.publish(_trace, now, sample, bound);
		_landing.commitAttempt(candidate, _arm_time, published);

		if (!published) {
			recordFailure(13, false);
			stop(now);
#if defined(KTY_CYCLE_TRACE)
			kty::cycle_trace.result(kty::CycleTrace::Result::PublishFailed);
#endif
			return;
		}
#if defined(KTY_CYCLE_TRACE)
		kty::cycle_trace.published(now, idle, bound.collective, _trace.request(2), bound.yaw_scale);
#endif

		// Only a successful, live in-air allocation can continue this
		// DESCEND. No landing authority comes from this timestamp.
		if (!idle && _guidance == Guidance::InertialDescend && _modes.continuingDescent()
		    && v.nav_state == Status::NAVIGATION_STATE_DESCEND) {
			if (_landing.blind_entry != v.nav_state_timestamp) {
				vehicle_land_detected_s land{};
				_land.copy(&land);
				_landing.commitBlind(hrt_absolute_time(), _arm_time, v.takeoff_time, v.nav_state_timestamp, land);
			}
		}

		_hole_pending = false;
		_resume_sample = 0;
		_resume_retried = false;
		_stall_reported = false;
		_sent = sample;
		_sent_nav = v.nav_state;
		_sent_hold = !idle && _guidance == Guidance::Hold && !_finish_takeoff;

		// An observer-only tick or a rejected result cannot complete the brake.
		if (_sent_hold || (v.nav_state != Status::NAVIGATION_STATE_AUTO_MISSION
						  && v.nav_state != Status::NAVIGATION_STATE_AUTO_RTL
						  && v.nav_state != Status::NAVIGATION_STATE_AUTO_LOITER)) {
			_mission_brake = false;
		}
		_sent_throttle = bound.published(_trace.throttle);
		_modes.retainPublishedThrottle(_trace, _sent_throttle);
		_skipped_once = false;
		_ramp_sequence = !idle && _climb && !_trace.flight.airborne;
		_driving = true;
		_frames.fetch_add(1);
		diagnoseGrowth(sample);
		reportFlight(hrt_absolute_time(), sample);
		if (_guidance == Guidance::Pilot && _pilot_record.timestamp_sample == sample && now >= _next_pilot_record) {
			_next_pilot_record = now + 50000;
			// The candidate is committed. Never substitute a requested differential
			// for missing allocation evidence, or label it a motor measurement.
			auto &d = _pilot_record;
			const auto &feedback = _trace.allocation;
			d.prediction_tau = float(_trace.prediction_tau);
			d.yaw_target_rate = float(_trace.tracking.rate(2));
			d.yaw_target_accel = float(_trace.tracking.acceleration(2));
			d.yaw_rate_estimate = float(_trace.axes[2].rate);
			d.yaw_disturbance = float(_trace.axes[2].filtered);
			d.yaw_effectiveness = float(_trace.effectiveness(2));
			d.yaw_request = float(_trace.request(2));
			d.yaw_feedback_time = feedback.missing ? 0 : feedback.completed;
			d.yaw_feedback = d.yaw_feedback_time ? float(feedback.realized(2)) : NAN;
			_pilot_record.timestamp = hrt_absolute_time();
			_pilot_status.publish(_pilot_record);
		}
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

		if (_mode != Modes::Mode::Stabilized) { publishVerticalIntent(now, idle ? NAN : _modes.allocationDown()); }

		if (_guidance == Guidance::Pilot && _mode != Modes::Mode::Stabilized && _trace.flight.airborne) {
			const auto &l = _h.local;
			_diagnostics.accepted(_arm_time, now, sample, _pilot_stamp, _diagnostic_stick, _nav_state,
					      _modes.heightCommand(), _trace, l.z_valid ? -l.z : NAN, -l.vz,
					      PX4_ISFINITE(l.az) ? -l.az : _h.up_acceleration, _h.up_acceleration,
					      float(_sent_throttle), idle, stages());
		} else {
			_diagnostics.endWindow();
		}
#if defined(KTY_SITL_RECEIPTS)
		_probe_pub.publish(_landing_probe.observe(hrt_absolute_time(), sample, receipt.sequence, v.nav_state,
				   _trace.vertical.hover));
#endif
	}

	void clear()
	{
		_wind.reset();
		_landing.blind_entry = _landing.blind_not_landed = 0;
		_ramp_sequence = false;
		_trace.reset();
		for (auto &axis : _growth) { axis = {}; }
		_position_entry = 0;
		_active = false;
		_modes.clear();
	}

	// Preserve the first input fault until the next PX4 arm edge.
	void recordFailure(unsigned code, bool gap)
	{
		if (_first_failure) { return; }

		_first_failure = code;
		_failure_time = hrt_absolute_time();
		_failure_kind = code == 8 ? (gap ? 5u : 1u + unsigned(_clock.fault())) : 0u;
		_failure_gyro = _h.imu.timestamp_sample;
		_failure_accel = _h.accel_end;
		_failure_gdt = _h.imu.delta_angle_dt;
		_failure_adt = _h.imu.delta_velocity_dt;
	}

	void Run() override
	{
		if (should_exit()) {
			_armed.unregisterCallback();
#ifdef CONFIG_ARCH_BOARD_PX4_SITL
			_history.unregisterCallback();
#endif
			stop(hrt_absolute_time());
			ScheduleClear();
#if defined(KTY_CYCLE_TRACE)
			kty::cycle_trace.close();
#endif
			exit_and_cleanup(desc);
			return;
		}

		parameter_update_s update{};

		if (_params.update(&update) || !_checked) {
			updateLandingLimits();
			updateManualSpeed();
			updateRouteLimits();

			// Match ManualControlSelector's COM_RC_LOSS_T sample timeout.
			float timeout{};
			_manual_timeout_us = param_get(param_find("COM_RC_LOSS_T"), &timeout) == PX4_OK
					     && timeout > 0.f && timeout * 1.e6f < float(UINT64_MAX)
					     ? static_cast<uint64_t>(timeout * 1.e6f) : 0;

			// Only the mixer inverse curve is live; report next-boot changes separately.
			if (!_checked) {
				if (!_native.physicalModel()) {
					PX4_WARN("reference dynamics: no airframe inertia");
				} else {
					PX4_INFO("physical dynamics configured");
				}
				_checked = true;
				clear();
			}

			_pending_model = _native.updateModelParameters();
		}

		// Layout changes follow the native allocator, not parameter delivery.
		_configured = _native.refreshGeometry() && _land_max > 0.f;

		if (!_configured || !_native.readyAt(_ready_sample)) { _ready_sample = 0; }

		// A recovered profile does not cancel an outstanding withdrawal.
		if (_standby_stamp && (_withdraw_pending || !_configured || !_native.readyAt(_standby_stamp))) {
			withdrawStandby();
		}

		// An arming-state callback can arrive without a new IMU sample.
		// Never treat a duplicate wake as a missing control command.
		if ((_running || _driving) && _armed.updated()) {
			Status v{};
			if (!_vehicle.copy(&v) || !running(v) || v.armed_time != _arm_time) {
				stop(hrt_absolute_time());
				clear();
				_running = false;
			}
		}

		expireSkip(hrt_absolute_time());

		// No history is itself a deadline case. The independent timer
		// must detect expiry even if the estimator never publishes another tuple.
		const auto check = hrt_absolute_time();
		if (_driving && !_stall_reported && _clock.progressExpired(check, _sent)) {
			recordFailure(8, false);
			_timing.fetch_add(1);
			++_grid_faults[3];
			_stall_reported = true;
			if (_modes.airborne()) {
				// No independent attitude source. Do not invent a new in-air
				// idle policy here. Native termination/lockdown stays authoritative.
				mavlink_log_critical(&_warning_log, "KTY: airborne control history stalled");
			} else {
				stop(check);
				_clock.invalidate();
				_modes.reanchor();
				_active = false;
				_last_step = 0;
			}
		}

		// An arming callback can revoke immediately, but cannot advance the oscillator.
		const auto wake = hrt_absolute_time();
		// In Gazebo lockstep a sensor delivery is the native 4 ms clock
		// edge. Do not consume it on a pre-sensor timer/arming wake.
#ifdef CONFIG_ARCH_BOARD_PX4_SITL
		const bool edge = _history.updated() && (!_stall_reported || _history.currentEdge(wake));
#else
		constexpr bool edge = true;
#endif
		if (edge && _clock.due(wake)) {
#if defined(KTY_CYCLE_TRACE)
			kty::cycle_trace.begin(_clock.tick(), _clock.missed());
#endif
			if (_clock.missed()) { ++_missed; }
			bool gap = false;
			const unsigned code = periodic(gap);
			_status.store(code);

			if (code) {
				_ready_sample = 0;
				withdrawStandby();
				if (_running) { recordFailure(code, gap); }

				// Do not integrate across missing measurements. Preserve flight
				// phase and the controller's reference through a timing gap.
				// Flush now, even if another tuple in this batch is valid.
				stop(hrt_absolute_time());

				_clock.invalidate();
				if (code != 7) {
					_modes.reanchor();
					_trace.allocation_time = 0;
					_active = false;
				} else {
					clear();
				}
				_rejected.fetch_add(1);
				if (code == 8) {
					_timing.fetch_add(1);

					if (gap) {
						++_queue_gaps;

					} else {
						++_grid_faults[unsigned(_clock.fault())];
					}

				} else if (code == 4) {
					++_pilot_rejects;

				} else if (code == 2) {
					++_pair_rejects;
				}
			} else {
				// Only an observer advanced on this tick can supply a command.
				output(code, hrt_absolute_time());
				if (_advanced) { _diagnostics.observed(_trace); }
			}
#if defined(KTY_CYCLE_TRACE)
			kty::cycle_trace.finish(_arm_time, _generation, code, gap, _clears.load(), hrt_absolute_time());
#endif
		}

		// HITL performs its handshake before the first sensor sample.
		// Periodic diagnostics must never trigger control or clear outputs.
		const uint64_t now = hrt_absolute_time();

		updatePower(now);

		if (now - _log >= 1000000) {
			_log = now;
			debug_array_s d{};
			d.timestamp = now;
			d.id = 743;
#if defined(KTY_H743_HITL)
			memcpy(d.name, "KTY_HITL", 9);
			// The host can verify the profile before it supplies any IMU
			// measurements. This is not a standby observer receipt.
			d.data[21] = _configured && (_arm_time || _native.trimReady()) ? 1.f : 0.f;
			d.data[22] = 2.f; // virtual motor range protocol
#else
			memcpy(d.name, "KTY_ESO", 8);
			if (_first_failure == 12) {
				d.data[21] = _failure_read;
				d.data[22] = _failure_compute;
			}
#endif
			d.data[23] = _running ? 1.f : 0.f;
			d.data[24] = _driving ? 1.f : 0.f;
			d.data[37] = 1.f; // PX4 state, not a private arm session
			_native.diagnostics(d.data);
			d.data[57] = float(_warnings | (_power.density_valid ? 8u : 0u)
					   | (_native.referenceVoltage() > 7.f && _power.valid && _power.volts > 7.f ? 16u : 0u)
					   | (_power.unsettled ? 32u : 0u));
			d.data[51] = float(_pending_model);
			d.data[15] = float(_holds);
			d.data[17] = float(_missed);
			d.data[55] = float(_history_bins);
			d.data[56] = float(_commit_expired);
			if (_first_failure == 12) { d.data[57] = _failure_age; }
			for (int i = 0; i < 3; ++i) { d.data[52 + i] = float(_trace.response(i)); }
			for (int i = 0; i < 3; ++i) { d.data[44 + i] = float(_trace.effectiveness(i)); }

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
			} else if (_advanced && !_status.load() && _active && _mode != Modes::Mode::Stabilized) {
				// Tagged normal diagnostics only. Never overwrite first-failure evidence.
				d.data[26] = -1.f;
				d.data[27] = float(_trace.height.mode);
				d.data[28] = float(_trace.height.trajectory.value);
				d.data[29] = float(_trace.height.trajectory.first);
				d.data[30] = float(_trace.height.velocity);
				d.data[31] = float(_trace.height.acceleration);
				d.data[32] = float(_trace.height.throttle);
				d.data[33] = float(_guidance);
				d.data[34] = float(_trace.height.error);
			}

			d.data[35] = float(_h.accel_end == _h.imu.timestamp_sample && _h.imu.timestamp_sample != 0);
			d.data[36] = 1.f; // paired IMU diagnostics present
			d.data[0] = _advanced ? float(_status.load()) : (_status.load() ? float(_status.load()) : 1.f);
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
			d.data[20] = float(_clears.load());

			d.data[16] = float(_aged);
			d.data[18] = float(_grid_faults[3]);

			if (_advanced && !_status.load() && _active) {
				for (unsigned i = 0; i < 3; ++i) {
					d.data[4 + i] = float(_trace.axes[i].disturbance);
				}

				d.data[7] = float(_trace.vertical.acceleration);
				d.data[8] = float(_trace.vertical.hover);
			}

#if defined(KTY_H743_HITL)
			// Missing geometry is not a verdict on the profile. The host
			// accepts a missing diagnostic while it waits for configuration.
			if (!_native.waitingForGeometry()) { _debug.publish(d); }
#else
			_debug.publish(d);
#endif
		}

		zeroOutput(hrt_absolute_time());
#ifdef CONFIG_ARCH_BOARD_PX4_SITL
		// Retain an independent wake for clear-only and disarmed duties.
		uint64_t next = wake + kty::ObserverClock::period;
#else
		uint64_t next = _clock.next();
#endif
		if (_driving && !_stall_reported && _sent + kty::ObserverClock::progress_limit < next) {
			next = _sent + kty::ObserverClock::progress_limit;
		}
		ScheduleAt(next);
#if !defined(KTY_H743_HITL)
		// Leave the HITL handshake's single-slot channel exclusive to 743.
		_diagnostics.flush(hrt_absolute_time(), _log, _debug);
#endif
	}

	// Only a genuinely new sample can start reacquisition. Never move _sent
	// until the allocator actually receives a new setpoint pair.
	bool reacquire(uint64_t now)
	{
		const auto &imu = _h.imu;
		Status v{};
		if (!_driving || _resume_sample || !_modes.airborne()
		    || _h.historical || _history.updated() || _h.epoch != _epoch
		    || _h.attitude.quat_reset_counter != _reset
		    || (_nav_state != Status::NAVIGATION_STATE_STAB && _nav_state != Status::NAVIGATION_STATE_ALTCTL
			&& _h.local.xy_reset_counter != _xy)
		    || (_nav_state != Status::NAVIGATION_STATE_STAB
			&& (_h.local.z_reset_counter != _z || _h.local.vz_reset_counter != _vz))
		    || imu.gyro_device_id != _gyro || imu.accel_device_id != _accel
		    || imu.gyro_calibration_count != _gc || imu.accel_calibration_count != _ac
		    || !_vehicle.copy(&v) || v.armed_time != _arm_time || !running(v) || v.nav_state != _nav_state
		    || !v.takeoff_time || v.takeoff_time > _sent) { return false; }

		if (!_clock.eligible(now, _attempt) || _clock.evidence() <= _sent) { return false; }
		_resume_sample = _clock.evidence();
		_trace.allocation_time = _last_step = 0;
		_modes.resumeAirborne(_sent_throttle);
		_wind.reset();
		return true;
	}

	bool overdue(uint64_t now)
	{
		// Only this revalidated sample may complete its own fresh commit
		// across the deadline. Never restart the progress timer on backlog.
		if (_resume_sample && _resume_sample == _clock.evidence() && _clock.valid(now)) { return false; }
		return _clock.progressExpired(now, _sent);
	}

	unsigned periodic(bool &gap)
	{
		_advanced = false;
		_pair_start = _pair_split = 0;
		uint64_t first_start{}, first_end{};
		bool fresh = false;
		const bool retry = _resume_sample != 0;
		const bool can_resync = _driving && !_resume_sample && _modes.airborne();
		bool resync = can_resync && _stall_reported;
		// Drain a bounded queue to validate each transition; only the newest
		// snapshot reaches the ESO. Never integrate historical deltas here.
		for (unsigned i = 0; i < kty_control_history_s::ORB_QUEUE_LENGTH && _history.update(&_h); ++i) {
			const auto gen = _history.get_last_generation();
			const bool skipped = _have_generation && gen != _generation + 1u;
			gap |= skipped;
			_generation = gen;
			_have_generation = true;
			peak(_batch_peak, i + 1);
			const auto now = hrt_absolute_time();
			// An observer-only reacquisition (arrival during evaluation or
			// exhausted compute margin) may try the next continuous tail
			// once. No replay, no reset of the old publication deadline.
			if (!i && retry) {
				if (_resume_retried || skipped || _resume_sample != _clock.evidence()
				    || _resume_sample <= _sent || now < _resume_sample
				    || now - _resume_sample > kty::ObserverClock::max_age + kty::Timing::period_us) {
					return 8;
				}
				_resume_sample = 0;
				_resume_retried = true;
				resync = true;
			}
			// At 800 Hz a four-entry queue can overflow before the deadline.
			if (!i && skipped && can_resync) { resync = true; }
			if (resync) {
				// Overflow returns the oldest retained tuple first. Check the
				// entire retained tail, but never integrate or actuate it.
				if (!i && !retry) { _clock.invalidate(); }
				const auto &imu = _h.imu;
				if ((i && skipped) || _h.epoch != _epoch || imu.gyro_device_id != _gyro
				    || imu.accel_device_id != _accel || imu.gyro_calibration_count != _gc
				    || imu.accel_calibration_count != _ac || !_clock.accept(_h, now)) { return 8; }
				fresh = true;
				continue;
			}
			if (gap) { return 8; }
			if (!_clock.accept(_h, now)) {
				if (_clock.fault() != kty::ObserverClock::Fault::Continuity || !_clock.singleHole(_h)
				    || !_driving || !_modes.airborne() || _hole_pending
				    || _clock.progressExpired(now, _sent)) { return 8; }

				_clock.invalidate();
				if (!_clock.accept(_h, now) || !_clock.valid(now)) { return 8; }
				_hole_pending = true;
				_modes.reanchor(_sent_throttle);
				_trace.allocation_time = 0;
				_last_step = 0;
			}

			// The next read overwrites _h. Preserve the first observed
			// ground-ramp interruption without replaying control inputs.
			_modes.checkGroundHistory(_h.imu.timestamp_sample, _h.local);
			_pair_start = _pair_split = 0;
			if (!i && !_hole_pending) {
				first_end = _h.imu.timestamp_sample;
				first_start = first_end - _h.imu.delta_angle_dt;
			} else if (i == 1 && !_hole_pending && first_end && !skipped
				   && first_end + _h.imu.delta_angle_dt == _h.imu.timestamp_sample) {
				_pair_start = first_start;
				_pair_split = first_end;
			}
			fresh = true;
		}

		const auto read = hrt_absolute_time();
		if (retry && !fresh) { return 0; }
		if (resync && fresh) {
			if (!reacquire(read)) { return 8; }
			if (gap) { ++_queue_gaps; }
		} else if (_clock.missed() || (_last_step && _clock.tick() != _last_step + kty::Timing::period_us)) {
			_modes.reanchor(_driving ? _sent_throttle : 0., _driving && !_clock.missed());
			_trace.allocation_time = 0;
			_last_step = 0;
		}
		// An empty queue alone is not an input fault. Do not turn an
		// expired cache into an observer update or a fresh command.
		if (fresh && _running && _driving && overdue(read)) { return 8; }
		if (!_clock.valid(read)) {
			if (fresh && !_clock.valid(_h.timestamp)) { return 2; }
			// Waiting for the next phase can age a valid snapshot past the limit.
			// No ESO correction, no ramp, no new publication. Do not relabel a
			// cache miss as a raw data gap. The existing progress bound still applies.
			if (fresh) { ++_aged; }
			return 0;
		}
		// reacquire() already established the empty-tail boundary.
		// Later arrivals belong to the next slot. Age and ownership are
		// still checked below and again before physical publication.
		_queued = !resync && _history.updated();
		_fresh_history = fresh;
		_read_delay = read - _h.timestamp;
		peak(_read_peak, _read_delay);
		if (!fresh) { ++_holds; }
		return process();
	}

	void updateLandingLimits()
	{
		// Both speeds are used by the native land detector, even before
		// an automatic landing. Only the heights can be missing at startup.
		float speed{}, limit{}, crawl{};

		if (param_get(param_find("MPC_LAND_SPEED"), &speed) != PX4_OK
		    || param_get(param_find("MPC_Z_VEL_MAX_DN"), &limit) != PX4_OK
		    || param_get(param_find("MPC_LAND_CRWL"), &crawl) != PX4_OK
		    || !PX4_ISFINITE(speed) || speed <= 0.f || !PX4_ISFINITE(crawl) || crawl <= 0.f
		    || !kty::bounds::valid_MPC_Z_VEL_MAX_DN(limit)) {
			PX4_WARN("invalid descent speeds, retaining previous profile");
			return;
		}

		float high{}, low{}, near_ground{};
		const bool heights = param_get(param_find("MPC_LAND_ALT1"), &high) == PX4_OK
				     && param_get(param_find("MPC_LAND_ALT2"), &low) == PX4_OK
				     && param_get(param_find("MPC_LAND_ALT3"), &near_ground) == PX4_OK
				     && kty::bounds::valid_MPC_LAND_ALT1(high) && kty::bounds::valid_MPC_LAND_ALT2(low)
				     && kty::bounds::valid_MPC_LAND_ALT3(near_ground);

		if (!heights) {
			PX4_WARN("invalid landing heights, retaining previous profile");
			if (_land_max > 0.f) { return; }
		}

		_land_max = limit;
		_land_speed = math::min(speed, limit);

		if (heights) {
			_land_high = math::max(high, low);
			_land_low = low;
			_land_near = near_ground;
			_land_crawl = math::min(crawl, limit);
		}
	}

	void updateManualSpeed()
	{
		float manual{}, limit{};

		if (param_get(param_find("MPC_VEL_MANUAL"), &manual) != PX4_OK
		    || param_get(param_find("MPC_XY_VEL_MAX"), &limit) != PX4_OK) {
			PX4_WARN("manual speed unavailable");
			manual = 0.f;
		}

		_modes.setManualSpeed(manual, limit);

		float up{NAN}, down{NAN}, yaw_rate{NAN};
		param_get(param_find("MPC_Z_VEL_MAX_UP"), &up);
		param_get(param_find("MPC_Z_VEL_MAX_DN"), &down);
		param_get(param_find("MPC_MAN_Y_MAX"), &yaw_rate);
		_modes.setPilotRates(up, down, yaw_rate);
	}

	void updateRouteLimits()
	{
		// Same limits as FlightTaskAuto::_updateTrajConstraints. Read on
		// parameter notification, never on the high-rate waypoint path.
		const auto read = [](const char *name) {
			float x{};
			return param_get(param_find(name), &x) == PX4_OK && PX4_ISFINITE(x) ? x : -1.f;
		};
		const float xy_err = read("MPC_XY_ERR_MAX");
		const float z_err = read("MPC_Z_ERR_MAX");
		const float z_radius = read("NAV_MC_ALT_RAD");
		const float xy_gain = read("MPC_XY_TRAJ_P");
		const float accel = read("MPC_ACC_HOR");
		const float jerk = read("MPC_JERK_AUTO");
		const float speed = read("MPC_XY_VEL_MAX");
		const float cruise = read("MPC_XY_CRUISE");
		const float up = math::min(read("MPC_Z_V_AUTO_UP"), read("MPC_Z_VEL_MAX_UP"));
		const float down = read("MPC_Z_V_AUTO_DN");
		const float accel_up = read("MPC_ACC_UP_MAX");
		const float accel_down = read("MPC_ACC_DOWN_MAX");
		const float radius = read("NAV_ACC_RAD");

		if (!(xy_err >= 0.f && z_err >= 0.f && xy_gain > 0.f && accel > 0.f && jerk > 0.f && speed > 0.f && cruise > 0.f && up > 0.f
		      && down > 0.f && accel_up > 0.f && accel_down > 0.f && radius > 0.f && z_radius > 0.f)) {
			PX4_WARN("invalid auto limits, keeping previous values");
			return;
		}

		_route.setMaxAllowedHorizontalError(xy_err);
		_route.setMaxAllowedVerticalError(z_err);
		_route.setVerticalAcceptanceRadius(z_radius);
		_route.setHorizontalTrajectoryGain(xy_gain);
		_route.setMaxAccelerationXY(accel);
		_route.setMaxVelocityXY(speed);
		_route.setMaxJerk(jerk);
		_xy_limit = speed;
		_cruise = cruise;
		_auto_up = up;
		_auto_down = down;
		_accel_up = accel_up;
		_accel_down = accel_down;
		_radius = radius;
	}

	bool currentTarget(const Status &v, uint64_t now)
	{
		// Navigator may retain a triplet across a mode change. Neither
		// that event nor navigator_status is a motor heartbeat.
		_navigator.update(&_navigator_status);
		_setpoints.update(&_triplet);
		const auto &sp = _triplet.current;

		// Navigator can retain a Loiter target across a mode change.
		// RTL instead resets the triplet on activation. A new envelope
		// alone is insufficient: PrecLand can republish a prior LAND
		// without refreshing the target's own timestamp. Likewise a
		// cached TAKEOFF revision must not re-enter height control.
		// A retained Loiter or RTL target must not resurrect a task target across a mission boundary.
		if (((v.nav_state == Status::NAVIGATION_STATE_AUTO_LOITER || v.nav_state == Status::NAVIGATION_STATE_AUTO_RTL)
		     && sp.timestamp <= _mission_boundary)
		    || !v.nav_state_timestamp || _navigator_status.timestamp < v.nav_state_timestamp
		    || (v.nav_state != Status::NAVIGATION_STATE_AUTO_LOITER && sp.timestamp < v.nav_state_timestamp)) {
			return false;
		}

		return _navigator_status.nav_state == v.nav_state && _navigator_status.timestamp <= now
		       && _navigator_status.failure == navigator_status_s::FAILURE_NONE
		       && sp.valid && sp.timestamp && sp.timestamp <= _triplet.timestamp && _triplet.timestamp <= now;
	}

	bool takeoffTarget(const Status &v, const vehicle_local_position_s &l, uint64_t now)
	{
		// Only Navigator resolves AMSL vs MIS_TAKEOFF_ALT. The MAX
		// ground ramp consumes a positive height above the current pad.
		if (!currentTarget(v, now) || _triplet.current.type != position_setpoint_s::SETPOINT_TYPE_TAKEOFF
		    || !_arm_time || _triplet.current.timestamp < _arm_time || !l.z_global || !l.z_valid) { return false; }

		const float height = _triplet.current.alt - (l.ref_alt - l.z);

		if (!kty::HeightControl::Input::validTakeoff(double(height) * 100.)) { return false; }

		_height = height;
		_pad_target = _triplet.current.timestamp;
		return true;
	}

	bool routeTarget(const Status &v, const vehicle_local_position_s &l, uint64_t now, Modes::Nav &nav)
	{
		if (!currentTarget(v, now)) { return false; }

		const auto &sp = _triplet.current;
		const bool land = sp.type == position_setpoint_s::SETPOINT_TYPE_LAND;

		if (v.nav_state != Status::NAVIGATION_STATE_AUTO_RTL && sp.type != position_setpoint_s::SETPOINT_TYPE_LOITER) {
			return false;
		}

		// Like FlightTaskAuto, the airborne TAKEOFF waypoint has a
		// position goal. Never turn velocity, idle or unknown commands
		// into position requests or a ground takeoff.
		switch (sp.type) {
		case position_setpoint_s::SETPOINT_TYPE_LAND:
			break;

		case position_setpoint_s::SETPOINT_TYPE_TAKEOFF:
		case position_setpoint_s::SETPOINT_TYPE_LOITER:
		case position_setpoint_s::SETPOINT_TYPE_POSITION:
			if (!l.z_global || !PX4_ISFINITE(l.ref_alt) || !PX4_ISFINITE(sp.alt)) { return false; }
			break;

		default:
			return false; // no position path; retain the existing Hold guidance
		}

		const matrix::Vector3f position{l.x, l.y, l.z};
		const matrix::Vector3f velocity{l.vx, l.vy, l.vz};
		matrix::Vector3f target{l.x, l.y, land ? l.z : l.ref_alt - sp.alt};

		if (_cruise <= 0.f || !position.isAllFinite() || !velocity.isAllFinite() || !target.isAllFinite()) {
			return false;
		}

		const bool reset = !_route_entry || _route_entry != v.nav_state_timestamp || _route_ref != l.ref_timestamp;
		const bool local_hold = !PX4_ISFINITE(sp.lat) || !PX4_ISFINITE(sp.lon);

		if (local_hold) {
			// Capture once, not once per update. The local reference can
			// change even when Navigator has not sent another target.
			if (reset || !_route_xy_locked) {
				_route_xy = matrix::Vector2f{l.x, l.y};
			}

			target(0) = _route_xy(0);
			target(1) = _route_xy(1);

		} else {
			if (!l.xy_global || !l.ref_timestamp || !(fabs(sp.lat) < 90. && fabs(sp.lon) <= 180.
			    && fabs(l.ref_lat) < 90. && fabs(l.ref_lon) <= 180.)) { return false; }

			// Match NavigationOutput's inverse (radius, latitude and wrap).
			kty::PvtInput::Local map{};
			map.initialized = true;
			map.lat0 = l.ref_lat * (M_PI / 180.);
			map.lon0 = l.ref_lon * (M_PI / 180.);
			kty::PvtInput::Result point{};
			point.available = true;
			point.lat = sp.lat;
			point.lon = sp.lon;
			map.update(point, sp.timestamp, 0, true);
			target(0) = float(.01 * map.north);
			target(1) = float(.01 * map.east);

			if (!target.isAllFinite()) { return false; }
		}

		_route_xy_locked = local_hold;

		if (reset) {
			_route.reset({}, velocity, position);
			_route_entry = v.nav_state_timestamp;
			_route_ref = l.ref_timestamp;
		}

		const float requested = PX4_ISFINITE(sp.cruising_speed) && sp.cruising_speed > 0.f ? sp.cruising_speed : _cruise;
		_route.setCruiseSpeed(math::min(requested, _xy_limit));
		_route.setTargetAcceptanceRadius(PX4_ISFINITE(sp.acceptance_radius) && sp.acceptance_radius > 0.f ?
					     sp.acceptance_radius : _radius);
		_route.setMaxAccelerationZ(target(2) < l.z ? _accel_up : _accel_down);
		_route.setMaxVelocityZ(target(2) < l.z ? _auto_up : math::min(_auto_down, _land_max));

		PositionSmoothing::PositionSmoothingSetpoints path{};
		_route.generateSetpoints(position, target, {NAN, NAN, NAN}, float(kty::Timing::period_us) * 1.e-6f, false, path);
		if (!path.unsmoothed_velocity.isAllFinite() || !path.position.isAllFinite()
		    || !path.velocity.isAllFinite() || !path.acceleration.isAllFinite()) { return false; }

		nav.target = path.position;
		nav.target_velocity = path.velocity;
		nav.target_acceleration = path.acceleration;
		nav.target_yaw = sp.yaw;
		return true;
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
		if (!_vehicle.copy(&v)) { return 3; }
		_running = running(v);

		// armed_time identifies a different flight, never a local grant.
#if defined(KTY_SITL_RECEIPTS)
		_landing_probe.epoch(v.armed_time, v.arming_state);
#endif
		if (v.armed_time != _arm_time) {
			stop(hrt_absolute_time());
			clear();
			_modes.newArm();
			_arm_time = v.armed_time;
			_reported_airborne = _lift_confirmed = _seen_unlanded = false;
			_lift_time = 0;
			_sent = 0;
			_ready_sample = 0;
			if (_arm_time) {
				_first_failure = 0;
				_warnings = 0;
			}
		}

		const bool automatic = v.nav_state == Status::NAVIGATION_STATE_AUTO_MISSION
				       || v.nav_state == Status::NAVIGATION_STATE_AUTO_TAKEOFF
				       || v.nav_state == Status::NAVIGATION_STATE_AUTO_RTL
				       || v.nav_state == Status::NAVIGATION_STATE_AUTO_LOITER
				       || v.nav_state == Status::NAVIGATION_STATE_AUTO_LAND
				       || v.nav_state == Status::NAVIGATION_STATE_DESCEND;
		const bool have_input = automatic || (_manual.copy(&m) && m.valid
					&& fabsf(m.roll) <= 1.f && fabsf(m.pitch) <= 1.f && fabsf(m.yaw) <= 1.f
					&& fabsf(m.throttle) <= 1.f);

		const uint64_t now = hrt_absolute_time();

		if (!stamp || stamp != l.timestamp_sample || stamp != imu.timestamp_sample
		    || stamp > _h.timestamp || _h.timestamp > now
		    || !_h.accel_end || _h.accel_end > imu.timestamp || imu.timestamp > _h.timestamp
		    || !imu.gyro_device_id || !imu.accel_device_id) { return 2; }

		if (!_clock.valid(now)) { ++_aged; return 0; }

		// Heading aid is not attitude validity. Use the current quaternion
		// and the axes required by the PX4 mode, even between heading fixes.
		if (imu.delta_angle_clipping || imu.delta_velocity_clipping) { return 9; }

		if (!v.timestamp || v.timestamp > now || !_configured) { return 3; }

		peak(_sensor_peak, _h.timestamp - stamp);
		observeMission(v);

		if (_nav_state != v.nav_state || _nav_activation != v.nav_state_timestamp) {
			if (v.nav_state == Status::NAVIGATION_STATE_AUTO_MISSION) {
				_mission_brake = true;

			} else if (_nav_state == v.nav_state && _nav_activation
				   && (v.nav_state == Status::NAVIGATION_STATE_AUTO_RTL
				       || v.nav_state == Status::NAVIGATION_STATE_AUTO_LOITER)) {
				// The observer may have missed both edges of a quick round trip.
				_mission_boundary = v.nav_state_timestamp;
				_mission_brake = _mission_brake || !_sent_hold;
			}
		}

		const bool pilot_transition = _nav_state != v.nav_state || _nav_activation != v.nav_state_timestamp;
		_nav_activation = v.nav_state_timestamp;
		if (_nav_state != v.nav_state) { _ramp_sequence = false; }
		_nav_state = v.nav_state;
		const auto previous_mode = _mode;
		const auto previous_guidance = _guidance;

		_guidance = Guidance::Pilot;
		switch (v.nav_state) {
		case Status::NAVIGATION_STATE_AUTO_TAKEOFF:
			_takeoff_entry = v.nav_state_timestamp;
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
		case Status::NAVIGATION_STATE_AUTO_MISSION:
			// A triplet alone cannot prove mission ownership. Brake with the
			// existing Hold controller; do not start a takeoff or follow it.
			_finish_takeoff = false;
			_mode = Modes::Mode::Position;
			_guidance = Guidance::Hold;
			break;
		case Status::NAVIGATION_STATE_AUTO_RTL:
			_mode = Modes::Mode::Position;
			_guidance = Guidance::Hold; // brake until Navigator publishes this activation's target
			break;
		case Status::NAVIGATION_STATE_AUTO_LAND:
			_mode = Modes::Mode::Position;
			_guidance = Guidance::Land;
			break;
		case Status::NAVIGATION_STATE_DESCEND:
			_mode = Modes::Mode::Altitude;
			_guidance = Guidance::Descend;
			break;
		case vehicle_status_s::NAVIGATION_STATE_STAB: _mode = Modes::Mode::Stabilized; break;
		case vehicle_status_s::NAVIGATION_STATE_ALTCTL: _mode = Modes::Mode::Altitude; break;
		case vehicle_status_s::NAVIGATION_STATE_POSCTL: _mode = Modes::Mode::Position; break;
		default: return 5;
		}

		// Commander and navigation arrive independently. While the horizontal
		// reference is invalid, do not use a stale earth-frame target or
		// cut vertical thrust waiting for Commander. No change of nav_state.
		if (_mode == Modes::Mode::Position && (!l.xy_valid || !l.v_xy_valid)) {
			const bool pilot_altitude = _guidance == Guidance::Pilot && l.heading_good_for_control
						    && _running && _modes.airborne();
			_mode = Modes::Mode::Altitude;

			// On an airborne pilot XY-only loss, keep the same height controller
			// and ALT stick mapping. Never start a new POS takeoff without XY.
			if (!pilot_altitude) {
				_guidance = _guidance == Guidance::Land ? Guidance::Descend : Guidance::VerticalHold;
			}
		}

		// Only the estimator can preserve the epoch across a qualified
		// whole-pair handover. ObserverClock already checked both windows.
		const bool handover = _gyro && _accel && _gyro != imu.gyro_device_id && _accel != imu.accel_device_id
				      && _epoch == _h.epoch && _reset == a.quat_reset_counter;

		if (handover) {
			_gyro = imu.gyro_device_id;
			_accel = imu.accel_device_id;
			_gc = imu.gyro_calibration_count;
			_ac = imu.accel_calibration_count;
			_wind.reset();
			_pair_start = _pair_split = 0;
		}

		if (_epoch != _h.epoch || _reset != a.quat_reset_counter
		    || _gyro != imu.gyro_device_id || _accel != imu.accel_device_id
		    || _gc != imu.gyro_calibration_count || _ac != imu.accel_calibration_count) {
			clear();
			_gc = imu.gyro_calibration_count;
			_ac = imu.accel_calibration_count;
			_epoch = _h.epoch;
			_reset = a.quat_reset_counter;
			_gyro = imu.gyro_device_id;
			_accel = imu.accel_device_id;
		} else if (previous_mode == _mode && _mode == Modes::Mode::Position
			   && (_xy != l.xy_reset_counter || _vxy != l.vxy_reset_counter)) {
			// A queue tail can include the recovery without the invalid sample.
			const bool keep_ramp = _driving && _running && _ramp_sequence && !_modes.airborne()
					       && _guidance == Guidance::Pilot && have_input && m.data_source == _source
					       && double(m.throttle) > Modes::neutral && !overdue(now);
			_modes.resetHorizontal();
			_trace.allocation_time = 0;
			_ramp_sequence = keep_ramp; // another XY reset may precede the next control tick
			_wind.reset();
		}

		if (_xy != l.xy_reset_counter || _vxy != l.vxy_reset_counter
		    || _z != l.z_reset_counter || _vz != l.vz_reset_counter) {
			_route_entry = 0;
		}

		// Only a continuous, centred manual handover may replace a target that
		// was seeded with the pre-repair vertical velocity.
		const unsigned manual_generation = _manual.get_last_generation();
		const bool input_continuous = manual_generation - _pilot_generation <= 1u
					      && m.timestamp_sample >= _arm_time && m.timestamp_sample <= m.timestamp
					      && m.timestamp <= now && now - m.timestamp_sample < _manual_timeout_us
					      && _pilot_stamp && m.timestamp_sample >= _pilot_stamp
					      && m.timestamp - _pilot_stamp < _manual_timeout_us;
		_pilot_generation = manual_generation;
		if (!_running || !have_input || !input_continuous || !m.timestamp_sample
		    || _guidance != Guidance::Pilot || !_modes.airborne()
		    || previous_guidance != Guidance::Pilot || m.data_source != _source
		    || !(fabs(double(m.throttle)) <= Modes::neutral)
		    || (v.nav_state != Status::NAVIGATION_STATE_ALTCTL && v.nav_state != Status::NAVIGATION_STATE_POSCTL)) {
			_pilot_transfer = 0;
		} else if (previous_mode == Modes::Mode::Stabilized) {
			_pilot_transfer = stamp;
		} else if (pilot_transition) {
			_pilot_transfer = 0;
		}

		// Keep the previous counters current even for inactive axes.
		_xy = l.xy_reset_counter;
		_vxy = l.vxy_reset_counter;
		if (l.z_valid && l.v_z_valid && PX4_ISFINITE(l.z) && PX4_ISFINITE(l.vz)) {
			const uint8_t dz = l.z_reset_counter - _z;
			const uint8_t dv = l.vz_reset_counter - _vz;

			if (dz || dv) {
				const bool recapture = !dz && dv == 1 && _h.impact_cut > _arm_time && _pilot_transfer
						       && _pilot_transfer >= _h.impact_cut && _pilot_transfer <= l.timestamp_sample
						       && _h.impact_cut < l.timestamp_sample
						       && l.timestamp_sample - _h.impact_cut <= 250000 + kty::Timing::progress_limit_us;
				_pilot_transfer = 0;
				const bool shift = !recapture && dz <= 1 && dv <= 1 && (!dz || PX4_ISFINITE(l.delta_z))
						   && (!dv || PX4_ISFINITE(l.delta_vz));
				_modes.resetVertical(shift ? (dz ? l.delta_z : 0.f) : l.z,
						     shift ? (dv ? l.delta_vz : 0.f) : l.vz, shift);
				_trace.allocation_time = 0;
				_z = l.z_reset_counter;
				_vz = l.vz_reset_counter;
			}
		}
		matrix::Quatd q{a.q[0], a.q[1], a.q[2], a.q[3]};

		if (!q.isAllFinite() || fabs(q.norm_squared() - 1.) > .001) { return 6; }

		q.normalize();
		// Corrected velocity differences can include navigation corrections.
		// Use the paired IMU projection; l.az remains a diagnostic only.
		const float down_accel = -_h.up_acceleration;
		const bool velocity = l.v_z_valid && PX4_ISFINITE(l.vz) && PX4_ISFINITE(down_accel);
		const bool vertical = velocity && l.z_valid && PX4_ISFINITE(l.z);
		Modes::Nav nav{l.x, l.y, l.vx, l.vy, l.z, l.vz, down_accel, l.xy_valid && l.v_xy_valid, vertical};

		// Commander decides whether to descend. The current IMU tuple
		// still advances the angle and rate loops during mode handover;
		// no pilot edge, velocity or height is synthesized.
		// Do not turn MAX's low-hover transition into a new mode or a
		// withdrawal while native landing is still being evaluated.
		const bool descent = v.nav_state == Status::NAVIGATION_STATE_DESCEND;
		const bool continuing = descent && _driving && _active && _sent_nav == v.nav_state
					&& _modes.continuingDescent()
					&& _landing.continuing(_arm_time, v.takeoff_time, v.nav_state_timestamp, _sent);
		const bool flying = _running && _modes.airborne();
		const bool pilot_valid = !automatic && have_input && m.timestamp_sample && m.timestamp_sample <= now;

		if (!flying && _running && _landing.active(_arm_time) && descent && !nav.z) {
			// MAX can clear its flight flag before native auto-disarm.
			// Keep producing fresh, zero-demand allocations, never a pilot input.
			_mode = Modes::Mode::Stabilized;
			_guidance = Guidance::GroundIdle;

		} else if ((flying || (_running && continuing)) && !nav.z && (_mode != Modes::Mode::Stabilized || !pilot_valid)) {
			const bool descend = v.nav_state == Status::NAVIGATION_STATE_DESCEND;

			if (velocity) {
				// Use MAX track3 without any position feedback. Only the
				// DESCEND decision requests downward velocity.
				nav.velocity_only = true;
				_mode = Modes::Mode::Altitude;
				_guidance = descend ? Guidance::Descend : Guidance::VerticalHold;

			} else {
				_mode = Modes::Mode::Stabilized;
				_guidance = descend ? Guidance::InertialDescend : Guidance::Level;
			}

		} else if (!automatic && !pilot_valid) {
			if (flying && nav.z) {
				_mode = Modes::Mode::Altitude;
				_guidance = Guidance::VerticalHold;

			} else if (_running || v.arming_state != Status::ARMING_STATE_DISARMED) {
				return _running ? 4 : 0;
			}
		}

		if (_mode != Modes::Mode::Stabilized && !nav.z && !nav.velocity_only) {
			// No step() on this path: reanchoring alone retains the
			// previous height command across a local vertical outage.
			if (_running && v.nav_state == Status::NAVIGATION_STATE_AUTO_TAKEOFF) {
				_modes.interruptGroundRamp(stamp);
			}
			return 10;
		}
		if (_mode == Modes::Mode::Position && !nav.xy) { return 11; }

		if (_guidance == Guidance::Takeoff) {
			if (!flying || _landing.active(_arm_time)) {
				if (takeoffTarget(v, l, now) && _modes.acceptsGroundTarget(_pad_target)) {
					nav.takeoff_stamp = _pad_target;

				} else {
					_guidance = Guidance::Hold;
				}

			} else if (currentTarget(v, now) && _triplet.current.timestamp > _pad_target
				   && _triplet.current.type == position_setpoint_s::SETPOINT_TYPE_TAKEOFF
				   && l.z_global && PX4_ISFINITE(l.ref_alt) && PX4_ISFINITE(_triplet.current.alt)) {
				// An in-air revision is an absolute target, not another
				// ground ramp. Navigator already resolved the AMSL floor.
				nav.takeoff_down = double(l.ref_alt) - double(_triplet.current.alt);
			}
		}

		const bool route_mode = v.nav_state == Status::NAVIGATION_STATE_AUTO_RTL
					|| v.nav_state == Status::NAVIGATION_STATE_AUTO_LOITER;

		if (!_mission_brake && flying && route_mode && _mode == Modes::Mode::Position
		    && !_landing.active(_arm_time) && routeTarget(v, l, now, nav)) {
			_guidance = _triplet.current.type == position_setpoint_s::SETPOINT_TYPE_LAND ?
				    Guidance::RouteLand : Guidance::Route;

		} else {
			_route_entry = 0;
		}

		if (_guidance == Guidance::Land || _guidance == Guidance::Descend || _guidance == Guidance::RouteLand) {
			nav.down_speed = _land_speed;

			// Without a valid height profile retain the checked base descent
			// speed. Never interpolate with uninitialized heights.
			if (_land_crawl > 0.f && (v.nav_state == Status::NAVIGATION_STATE_AUTO_LAND || _guidance == Guidance::RouteLand)) {
				home_position_s home{};
				const bool valid_home = _home.copy(&home) && home.valid_alt && PX4_ISFINITE(home.z);
				const float bottom = l.dist_bottom_valid && PX4_ISFINITE(l.dist_bottom) ? l.dist_bottom : NAN;
				const float height = flight_task::distanceToGround(bottom, l.z, valid_home, home.z);
				// MPC_Z_VEL_MAX_DN is shared with manual control. Do not
				// accelerate the high leg of LAND when raising the pilot span.
				const float profile_max = math::min(_land_max, math::max(_auto_down, math::max(_land_speed, _land_crawl)));
				const float planned = flight_task::landingSpeed(height, bottom, _land_high, _land_low,
						      _land_near, _land_speed, profile_max, _land_crawl);
				// Single-precision interpolation at the upper endpoint may
				// overshoot the valid maximum and invalidate DirectLand.
				nav.down_speed = math::constrain(planned, math::min(_land_speed, _land_crawl), profile_max);
			}
		}

		nav.continue_descent = continuing && !_landing.active(_arm_time);
		nav.takeoff_selected = v.nav_state == Status::NAVIGATION_STATE_AUTO_TAKEOFF;
		Modes::Pilot pilot{};
		if (_guidance == Guidance::Pilot && pilot_valid) {
			pilot = {m.roll, m.pitch, m.yaw, m.throttle};
		}

		// A mode switch can arrive on an observer-only tick.
		// Invalidate both commands even when the divider is not due.
		_takeoff_stick = _running && _guidance == Guidance::Pilot
				 && !Modes::idleStick(_mode == Modes::Mode::Stabilized, pilot.throttle);
		if (_running && _landing.active(_arm_time) && (_guidance == Guidance::Takeoff || _takeoff_stick)) {
			// Match idle release to the actual target, not the mode entry or
			// triplet envelope. Do not advance a ramp on a stale request.
			const uint64_t demand = _takeoff_stick ? m.timestamp_sample : nav.takeoff_stamp;
			vehicle_land_detected_s land{};
			const bool fresh = !_queued && !_h.historical && _landing.freshDemand(_arm_time, stamp, demand)
					   && kty::LandingIdle::authorized(v.failsafe, v.nav_state_user_intention, v.nav_state);

			// Check on every live auto retry, including the release tick
			// after a ground reset on a non-control observer tick.
			if (fresh && _land.copy(&land) && kty::LandingIdle::landed(hrt_absolute_time(), land)) {
				// At equal idle MAX can still indicate flight. PX4 owns
				// touchdown; do not repeat its motion or dwell checks.
				if (_modes.airborne()) { _modes.clear(); }

			} else if (_guidance == Guidance::Takeoff) {
				// Never inhibit a pilot pull-up on an ambiguous landing.
				_guidance = Guidance::Hold;
			}
		}

		_climb = _takeoff_stick && _mode != Modes::Mode::Stabilized;
		// The selector may expire and reacquire the same source in one
		// update. Do not join descent evidence across a lost sample stream.
		if (_source != m.data_source || (_pilot_stamp && m.timestamp_sample && m.timestamp_sample != _pilot_stamp
		    && (m.timestamp_sample < _pilot_stamp || m.timestamp_sample - _pilot_stamp >= _manual_timeout_us
			|| (m.timestamp >= _pilot_stamp && m.timestamp - _pilot_stamp >= _manual_timeout_us)))) {
			_landing.interrupt();
			_diagnostics.endWindow();
		}

		if (!_climb || _source != m.data_source) { _ramp_sequence = false; }
		_source = m.data_source;
		_pilot_stamp = m.timestamp_sample;
		if (_mode != previous_mode || _guidance != previous_guidance) {
			_landing.interrupt();
			_diagnostics.endWindow();
			_ramp_sequence = false;
			_trace.allocation_time = 0;
			_modes.discardCommand();
		}

		if (_resume_sample && _resume_sample == _clock.evidence() && _running && _guidance == Guidance::Pilot) {
			_modes.recapture(nav);
		}

		if (!_running) { pilot = {0., 0., 0., _mode == Modes::Mode::Stabilized ? -1. : 0.}; }

		// Date the Altitude -> Position upgrade to its first accepted
		// sensor tuple. Missing XY before that edge is not a current loss.
		if (_mode != Modes::Mode::Position) {
			_position_entry = 0;
		} else if (_active && previous_mode == Modes::Mode::Altitude) {
			_position_entry = _clock.tick();
		}

		if (_running && _driving && overdue(now)) { return 8; }
		if (!observe(q, nav, pilot)) { return 7; }
		if (_running && _driving && overdue(hrt_absolute_time())) { return 8; }
		if (!_running && !_arm_time && !_h.historical && v.arming_state == Status::ARMING_STATE_DISARMED) {
			_ready_sample = _clock.evidence();
		}

		_last_step = _clock.tick();
		_advanced = true;
		return 0;
	}

	// The land detector sends transitions immediately and stable state at
	// 1 Hz. Check its publication clock, not the earlier IMU bin boundary.
	// This is only a learning condition; it never authorizes thrust.
	static bool freeToLearn(const vehicle_land_detected_s &land, uint64_t now)
	{
		return land.timestamp && land.timestamp <= now && now - land.timestamp <= 1250000
		       && !land.ground_contact && !land.maybe_landed && !land.landed && !land.freefall
		       && !land.in_ground_effect && !land.in_descend;
	}

	bool observe(const matrix::Quatd &q, Modes::Nav nav, const Modes::Pilot &pilot)
	{
		const auto aligned = matrix::Quatd{matrix::Euler<double>{0., 0., M_PI / 2.}}
				     * matrix::Quatd{q(0), q(1), -q(2), -q(3)};
		const double yaw = 2. * atan2(aligned(3), aligned(0));
		kty::QuadRateLoop::Sample s{};
		s.time_us = _clock.tick();
		const auto entered = hrt_absolute_time();
		const auto sample = _clock.evidence();
		s.late_bin = _queued || _h.historical || !_clock.eligible(entered, _attempt);
		s.observer_only = s.late_bin;
		if (s.observer_only) { ++_history_bins; }
		s.stopped = !_running || sample < _arm_time;
		s.tilt = matrix::Quatd{matrix::Euler<double>{0., 0., -yaw}} * aligned;
		s.idle = _guidance == Guidance::Pilot && !s.stopped && Modes::idleStick(_mode == Modes::Mode::Stabilized, pilot.throttle);
		s.cosine = 1. - 2. * (q(1) * q(1) + q(2) * q(2));
		s.environment = _power.factor;
		// Freeze the residual, not the controls, once growth is confirmed.
		s.environment_unsettled = _power.unsettled || _warnings != 0;
		s.gyro = matrix::Vector3d{_h.rate_frd[0], -_h.rate_frd[1], -_h.rate_frd[2]};
		s.up_acceleration = double(_h.up_acceleration) * 100.;
		vehicle_land_detected_s land{};
		s.measurement = _h.imu.timestamp_sample;
		s.accel_end = _h.accel_end;
		s.free_flight = !nav.velocity_only && _guidance != Guidance::Level && _guidance != Guidance::InertialDescend
				&& !_landing.active(_arm_time) && !_queued && !_h.historical && _land.copy(&land) && freeToLearn(land, hrt_absolute_time());
		const auto &imu = _h.imu;
		const matrix::Vector3d dv{imu.delta_velocity[0], imu.delta_velocity[1], imu.delta_velocity[2]};
		const auto specific = q.rotateVector(dv) * (1.e8 / imu.delta_velocity_dt);
		const auto up = q.rotateVector(matrix::Vector3d{0., 0., -1.});
		nav.motion_enu = _h.motion_enu_rad;
		nav.disturbance = _wind.update(s.measurement, !s.stopped && !_landing.active(_arm_time) && _modes.airborne(),
					      {specific(1), specific(0), -specific(2)}, {up(1), up(0), -up(2)}, _pair_start, _pair_split);
		_native.feedback(s, entered);

		// Never cache a last good fit, including during braking or recovery.
		if (Modes::mayReadRpm(_mode, s, _modes.airborne(), _landing.active(_arm_time))) {
			kty_rpm_model_s model{};
			if (_rpm_model.copy(&model)) {
				s.rpm_tau = kty::RpmModel::read(model, hrt_absolute_time(), _arm_time, float(s.dynamics.tau));
			}
		}

		if (s.applied.missing && _guidance == Guidance::Pilot && _mode != Modes::Mode::Stabilized) {
			_modes.missingPilotRamp(_driving && _running && _climb && _ramp_sequence && !s.stopped, _sent_throttle);
		}

		if (!_modes.step(_mode, pilot, nav, s, yaw, _trace, _position_entry, _guidance, double(_height) * 100., _finish_takeoff, _mission_brake)) { return false; }
#if defined(KTY_CYCLE_TRACE)
		kty::cycle_trace.observe(s, _trace, nav, pilot, yaw, entered, _pilot_stamp, uint8_t(_mode),
					 uint8_t(_guidance), _nav_state, _modes.heightCommand());
#endif

		if (_trace.allocation_time == s.time_us) {
			_candidate_start = entered;
			_diagnostic_stick = float(pilot.throttle);
#if defined(KTY_SITL_RECEIPTS)
			const bool descending = _guidance == Guidance::Land || _guidance == Guidance::RouteLand
					       || _guidance == Guidance::Descend || _guidance == Guidance::InertialDescend
					       || (_mode == Modes::Mode::Stabilized && s.idle);
			_landing_probe.capture(s, sample, descending, uint8_t(_guidance), uint8_t(_mode), _h.attitude.quat_reset_counter, _h.local);
#endif
			if (_guidance == Guidance::Pilot && entered >= _next_pilot_record) {
				auto &d = _pilot_record;
				d.timestamp_sample = sample;
				d.stick_sample = _pilot_stamp;
				d.wind_gap_resets = _wind.gapResets();
				d.wind_joined_pairs = _wind.joinedPairs();
				d.roll = float(pilot.roll);
				d.pitch = float(pilot.pitch);
				d.yaw_stick = float(pilot.yaw);
				d.mode = static_cast<uint8_t>(_mode);
				d.heading_aided = _h.local.heading_good_for_control;
				d.yaw_enu_rad = float(yaw);
				for (int i = 0; i < 2; ++i) {
					d.velocity_enu[i] = _mode == Modes::Mode::Position ? float(_trace.horizontal.velocity(i) * .01) : NAN;
					d.wind_enu[i] = float(nav.disturbance(i) * .01);
					d.tilt_flu[i] = float(_trace.tilt_goal(i));
				}
			}
		}
		_count.fetch_add(1);
		_active = true;
		return true;
	}

	uORB::Subscription _rpm_model{ORB_ID(kty_rpm_model)};
	uORB::Publication<kty_pilot_status_s> _pilot_status{ORB_ID(kty_pilot_status)};
	kty_pilot_status_s _pilot_record{};
	uint64_t _next_pilot_record{};
	uint64_t _pair_start{}, _pair_split{};
	kty::HorizontalDisturbance _wind{};
	kty::PowerSchedule _power{};
	kty::Oscillation _growth[3]{};
	unsigned _warnings{};
	orb_advert_t _warning_log{};
	uORB::Subscription _battery{ORB_ID(battery_status)};
	uORB::Subscription _air{ORB_ID(vehicle_air_data)};
	uORB::Subscription _baros[4]{{ORB_ID(sensor_baro), 0}, {ORB_ID(sensor_baro), 1},
				       {ORB_ID(sensor_baro), 2}, {ORB_ID(sensor_baro), 3}};
	bool _running{}, _queued{}, _climb{}, _ramp_sequence{}, _skipped_once{};
	double _sent_throttle{};
	uint8_t _source{};
	bool _takeoff_stick{};
	uint64_t _pilot_stamp{};
	kty::FlightDiagnostics _diagnostics{};
	float _diagnostic_stick{};
	bool _fresh_history{};
	uint64_t _candidate_start{}, _read_delay{};
	float _failure_read{}, _failure_compute{}, _failure_age{};
	px4::atomic<unsigned> _sensor_peak{0}, _read_peak{0}, _compute_peak{0}, _batch_peak{0}, _skipped{0}, _air_skipped{0};
	Guidance _guidance{};
	float _height{};
	PositionSmoothing _route{};
	matrix::Vector2f _route_xy{};
	bool _route_xy_locked{};
	uint64_t _route_entry{}, _route_ref{};
	float _cruise{}, _xy_limit{}, _auto_up{}, _auto_down{}, _accel_up{}, _accel_down{}, _radius{};
	uORB::Subscription _navigator{ORB_ID(navigator_status)};
	uORB::Subscription _setpoints{ORB_ID(position_setpoint_triplet)};
	navigator_status_s _navigator_status{};
	position_setpoint_triplet_s _triplet{};
	float _land_high{}, _land_low{}, _land_near{};
	float _land_speed{}, _land_max{}, _land_crawl{};
	uORB::Subscription _home{ORB_ID(home_position)};
	unsigned _first_failure{}, _failure_kind{};
	uint64_t _arm_time{}, _failure_time{}, _failure_gyro{}, _failure_accel{};
	uint32_t _failure_gdt{}, _failure_adt{};
	uint8_t _nav_state{};
	uint64_t _lift_time{};
	bool _reported_airborne{}, _lift_confirmed{}, _seen_unlanded{};
	uORB::Publication<kty_flight_state_s> _flight_state{ORB_ID(kty_flight_state)};
	uORB::Subscription _mission{ORB_ID(mission_result)};
	uint64_t _takeoff_entry{};
	uint64_t _pad_target{};
	bool _finish_takeoff{};
	bool _mission_brake{};
	bool _saw_mission{};
	bool _sent_hold{};
	uint64_t _nav_activation{};
	uint64_t _mission_boundary{};
#if defined(KTY_SITL_RECEIPTS)
	kty::SitlLandingProbe _landing_probe{};
	uORB::Publication<kty_landing_probe_s> _probe_pub{ORB_ID(kty_landing_probe)};
	uORB::Publication<kty_control_receipt_s> _receipts{ORB_ID(kty_control_receipt)};
#endif
	uORB::Subscription _control_mode{ORB_ID(vehicle_control_mode)};
	// Single writer on INS2. Keep the epoch restriction across in-process
	// stop/start; never clear it on a mode change, kill or clock reset.
	inline static kty::LandingIdle _landing{};
	uint64_t _manual_timeout_us{};
	uORB::Subscription _land{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _params{ORB_ID(parameter_update)};
	bool _initialized{}, _configured{}, _checked{}, _pending_model{};
	uORB::SubscriptionCallbackWorkItem _armed{this, ORB_ID(actuator_armed)};
	kty::NativeAllocation _native;
	uORB::Publication<trajectory_setpoint_s> _trajectory{ORB_ID(trajectory_setpoint)};
	px4::atomic<unsigned> _intent_errors{0};
	uint64_t _intent_stamp{};
	float _intent_down{};
	px4::atomic<unsigned> _frames{0}, _clears{0};
	px4::atomic<unsigned> _zeros{0}, _zero_errors{0};
	uint64_t _next_zero{};
	uint64_t _sent{}, _resume_sample{};
	uint8_t _sent_nav{};
	uint32_t _history_bins{}, _commit_expired{};
	bool _driving{};
	kty::ObserverClock _clock{};
	uint64_t _ready_sample{}, _standby_stamp{};
	bool _withdraw_pending{};
	uint64_t _last_step{}, _epoch{}, _attempt{};
	bool _advanced{}, _hole_pending{}, _stall_reported{}, _resume_retried{};
	uint32_t _holds{}, _missed{}, _aged{};
	uint64_t _position_entry{};
	bool _active{}, _have_generation{};
	uint32_t _generation{};
	uint8_t _gc{}, _ac{};
	px4::atomic<unsigned> _rejected{0}, _timing{0};
#ifdef CONFIG_ARCH_BOARD_PX4_SITL
	// updated() also reports a retained backlog on the pre-sensor timer
	// wake. Date the actual publish callback, not the consumer cursor.
	class LockstepHistory final : public uORB::SubscriptionCallbackWorkItem
	{
	public:
		using SubscriptionCallbackWorkItem::SubscriptionCallbackWorkItem;
		~LockstepHistory() override { unregisterCallback(); }
		void call(unsigned generation) override
		{
			_edge.store(hrt_absolute_time());
			SubscriptionCallbackWorkItem::call(generation);
		}
		bool currentEdge(uint64_t wake) const
		{
			const auto edge = _edge.load();
			return edge && wake >= edge && wake - edge < kty::ObserverClock::period;
		}
	private:
		px4::atomic<hrt_abstime> _edge{0};
	};
	LockstepHistory _history{this, ORB_ID(kty_control_history)};
#else
	uORB::Subscription _history{ORB_ID(kty_control_history)};
#endif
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
	unsigned _pilot_generation{};
	uint64_t _pilot_transfer{};
	uint8_t _reset{}, _xy{}, _vxy{}, _z{}, _vz{};
};

ModuleBase::Descriptor KtyControl::desc{spawn, unknown, usage};

extern "C" __EXPORT int kty_control_main(int argc, char *argv[])
{
	return ModuleBase::main(KtyControl::desc, argc, argv);
}
