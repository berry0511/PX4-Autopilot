#include "QuadRateLoop.hpp"
#include "X500Shadow.hpp"
#include <cstring>
#include <cstdlib>
#include <lib/parameters/param.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/actuator_armed.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/kty_control_history.h>
#include <uORB/topics/sensor_gps.h>
#if defined(KTY_SITL_RECEIPTS)
#include <uORB/topics/kty_control_receipt.h>
#endif
#include <uORB/topics/kty_flight_state.h>
#include <uORB/topics/vehicle_local_position.h>
#include <drivers/drv_hrt.h>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_imu.h>

class KtyControl final : public ModuleBase, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;
	KtyControl() : ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::INS2) {}
	~KtyControl() override
	{
		perf_free(_receipt_errors);
		perf_free(_historical);
		perf_free(_missed);
		perf_free(_split);
		perf_free(_mapped);
		perf_free(_ticks);
		perf_free(_allocations);
		perf_free(_rejects);
		perf_free(_breaks);
		perf_free(_air);
		perf_free(_ground);
		perf_free(_seeds);
		perf_free(_holds);
		perf_free(_invalid_nav);
	}

	static int spawn(int argc, char **argv)
	{
		const bool flight = argc == 2 && strcmp(argv[1], "-f") == 0;
		float height{};

		if (flight) {
			const auto enabled = [](const char *key) {
				const char *v = std::getenv(key);
				return v && !strcmp(v, "1");
			};
			const char *model = std::getenv("PX4_SIM_MODEL");

			if (!enabled("PX4_KTY_X500_FLIGHT") || enabled("PX4_KTY_X500_STOP") || enabled("PX4_KTY_X500_BENCH")
			    || enabled("PX4_KTY_X500_SHADOW") || !model || strcmp(model, "gz_x500")
			    || param_get(param_find("MIS_TAKEOFF_ALT"), &height) != PX4_OK || !(height >= .5f && height <= 5.f)) {
				return PX4_ERROR;
			}
		}

		const bool buffered = flight || (argc == 2 && strcmp(argv[1], "-o") == 0);
		const bool x500 = buffered || (argc == 2 && strcmp(argv[1], "-x") == 0);
		const bool detect = x500 || (argc == 2 && strcmp(argv[1], "-s") == 0);
		const bool nav = detect || (argc == 2 && strcmp(argv[1], "-n") == 0);

		if (!nav && argc != 1) {
			return PX4_ERROR;
		}

		auto *p = new KtyControl();

		if (p) {
			desc.object.store(p);
			desc.task_id = task_id_is_work_queue;

			p->_buffered = buffered;
			p->_flight = flight;
			p->_height_cm = double(height) * 100.;
			p->_x500 = x500;
			p->_nav = nav;
			p->_detect = detect;

			if (buffered) {
#if defined(KTY_SITL_RECEIPTS)
				p->_receipts.advertise();
#endif
				p->_flight_state.advertise();
			}

			if ((nav ? p->_local : p->_att).registerCallback()) {
				p->ScheduleNow();
				return PX4_OK;
			}

			desc.object.store(nullptr);
			desc.task_id = -1;
			delete p;
		}

		return PX4_ERROR;
	}

	int print_status() override
	{
		PX4_INFO("%s", _flight ? "x500 takeoff/hold SITL" :
			 _buffered ? "KTY stop frames only" : "ground shadow only; no actuator interface");

		if (_x500) {
			perf_print_counter(_mapped);
			perf_print_counter(_historical);
			perf_print_counter(_missed);
			perf_print_counter(_split);
		}

		if (_buffered) {
			perf_print_counter(_receipt_errors);
		}

		perf_print_counter(_ticks);
		perf_print_counter(_allocations);
		perf_print_counter(_rejects);
		perf_print_counter(_breaks);

		if (_nav) {
			PX4_INFO("%s", _flight ? "Commander gated" : _detect ? "MAX state shadow" : "numerical hold fixture");
			perf_print_counter(_ground);
			perf_print_counter(_air);
			perf_print_counter(_seeds);
			perf_print_counter(_holds);
			perf_print_counter(_invalid_nav);
		}

		return 0;
	}

	static int usage(const char *)
	{
		PRINT_MODULE_USAGE_NAME("kty_control", "controller");
		PRINT_MODULE_USAGE_COMMAND("start");
		PRINT_MODULE_USAGE_PARAM_FLAG('n', "Synchronous navigation hold replay, no outputs", true);
		PRINT_MODULE_USAGE_PARAM_FLAG('s', "Navigation shadow with MAX flight-state detection", true);
		PRINT_MODULE_USAGE_PARAM_FLAG('x', "x500 state shadow with private motor frames, no outputs", true);
		PRINT_MODULE_USAGE_PARAM_FLAG('o', "Publish only disarm frames on actuator_motors", true);
		PRINT_MODULE_USAGE_PARAM_FLAG('f', "Native x500 flight SITL only", true);
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return 0;
	}

	static int unknown(int, char **) { usage(nullptr); return PX4_ERROR; }

private:
	bool publishStop(uint64_t sample, uint64_t *marker_time = nullptr)
	{
		actuator_motors_s stop{};
		stop.timestamp = hrt_absolute_time();
		if (sample && (sample > stop.timestamp || stop.timestamp - sample > 2500)) {
			return false;
		}

		stop.timestamp_sample = sample;

		for (float &value : stop.control) {
			value = NAN;
		}

		if (!_drive.publish(stop)) {
			return false;
		}

		if (marker_time) {
			*marker_time = stop.timestamp;
		}

		return true;
	}

	void publishFlight(uint64_t sample)
	{
		kty_flight_state_s state{};
		state.timestamp = hrt_absolute_time();
		state.timestamp_sample = sample;
		state.airborne = sample != 0 && _trace.flight.airborne;

		if (!_flight_state.publish(state)) {
			perf_count(_receipt_errors);
		}
	}

	bool permitted(const vehicle_local_position_s &l)
	{
		vehicle_status_s v{};
		actuator_armed_s a{};
		const auto now = hrt_absolute_time();

		if (!_status.copy(&v) || !_armed.copy(&a) || !v.timestamp || now - v.timestamp > 750000
		    || !a.timestamp || now - a.timestamp > 750000) {
			return false;
		}

		if (!a.armed && v.arming_state == vehicle_status_s::ARMING_STATE_DISARMED) {
			_disarmed_seen = v.pre_flight_checks_pass && !v.failsafe && !v.gcs_connection_lost;
			return false;
		}

		const bool takeoff = v.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_TAKEOFF;
		const bool hold = v.nav_state == vehicle_status_s::NAVIGATION_STATE_AUTO_LOITER;

		if (!_launched && v.arming_state == vehicle_status_s::ARMING_STATE_ARMED && !takeoff) {
			_disarmed_seen = false;
		}

		return _disarmed_seen && !_blocked && a.armed && !a.kill && !a.lockdown && !a.termination
		       && !a.in_esc_calibration_mode && v.arming_state == vehicle_status_s::ARMING_STATE_ARMED
		       && !v.failsafe && !v.gcs_connection_lost && (takeoff || (_launched && hold))
		       && l.heading_good_for_control && l.ref_timestamp && !_trace.flight.crash
		       && PX4_ISFINITE(l.eph) && PX4_ISFINITE(l.evh) && l.eph > 0.f && l.evh > 0.f;
	}

	bool drive(const actuator_motors_s &frame)
	{
		vehicle_thrust_setpoint_s thrust{};
		thrust.timestamp_sample = frame.timestamp_sample;
		thrust.timestamp = frame.timestamp;
		thrust.xyz[2] = -static_cast<float>(_trace.allocation.collective * .01);
		return _thrust.publish(thrust) && _drive.publish(frame);
	}

	void revoke()
	{
		if (_launched) {
			_blocked = true;
			_launched = false;
			actuator_motors_s off{};
			off.timestamp = hrt_absolute_time();

			for (float &value : off.control) {
				value = NAN;
			}

			_drive.publish(off);
			vehicle_thrust_setpoint_s thrust{};
			thrust.timestamp = off.timestamp;
			_thrust.publish(thrust);
			PX4_WARN("x500 output revoked");
		}
	}

	void interrupt()
	{
		revoke();

		if (_last.timestamp_sample) {
			if (_buffered && !_flight && !publishStop(0)) {
				perf_count(_rejects);
			}

			if (_buffered) {
				publishFlight(0);
			}

			perf_count(_breaks);
			_last = {};
			_trace = {};
			_anchor = {};
			_yaw_goal = 0.;
		}
	}

	void Run() override
	{
		if (should_exit()) {
			(_nav ? _local : _att).unregisterCallback();
			interrupt();
			ScheduleClear();
			exit_and_cleanup(desc);
			return;
		}

		ScheduleDelayed(10000);

		if (_buffered && !_history_ready) {
			_history_ready = _history.advertised();
		}

		vehicle_attitude_s a{};

		vehicle_local_position_s l{};

		// NavigationOutput publishes attitude first, then local position.
		if (!(_nav ? _local.update(&l) : _att.update(&a))) {
			if (_last.timestamp_sample && hrt_elapsed_time(&_last.timestamp_sample) > 10000) {
				interrupt();
			}

			return;
		}

		vehicle_imu_s imu{};

		if ((_nav && !_att.copy(&a)) || !_imu.copy(&imu)) {
			interrupt();
			return;
		}

		// The local callback can race the next attitude/IMU publication. Wait for
		// its matching local callback, never drive or advance on a split tuple.
		// recover() must still validate every skipped sample from the paired queue.
		if (_buffered && _last.timestamp_sample && l.timestamp_sample == _last.timestamp_sample + 1250
		    && hrt_elapsed_time(&l.timestamp_sample) <= 2500
		    && (a.timestamp_sample > l.timestamp_sample || imu.timestamp_sample > l.timestamp_sample)
		    && a.timestamp_sample >= l.timestamp_sample && imu.timestamp_sample >= a.timestamp_sample
		    && imu.timestamp_sample - l.timestamp_sample <= 2500
		    && (a.timestamp_sample - l.timestamp_sample) % 1250 == 0
		    && (imu.timestamp_sample - l.timestamp_sample) % 1250 == 0) {
			perf_count(_split);

			if (_local.updated()) {
				ScheduleNow();
			}

			return;
		}

		if (!valid(a, l, imu)) {
			interrupt();
			return;
		}

		if (_last.timestamp_sample && !continuous(a, l, imu)) {
			if (!_buffered || !recover(a, l, imu)) {
				if (_launched) {
					PX4_WARN("x500 continuity lost: last %llu current %llu",
						 (unsigned long long)_last.timestamp_sample, (unsigned long long)a.timestamp_sample);
				}

				interrupt();
			}
		}

		if (hrt_elapsed_time(&a.timestamp_sample) > 2500) {
			interrupt();
			perf_count(_rejects);
			return;
		}

		compute(a, l, imu, false);
	}

	bool valid(const vehicle_attitude_s &a, const vehicle_local_position_s &l, const vehicle_imu_s &imu)
	{
		if (_nav && (a.timestamp_sample != l.timestamp_sample || a.timestamp != l.timestamp
			     || !l.xy_valid || !l.v_xy_valid || !l.z_valid || !l.v_z_valid
			     || !PX4_ISFINITE(l.x) || !PX4_ISFINITE(l.y) || !PX4_ISFINITE(l.z)
			     || !PX4_ISFINITE(l.vx) || !PX4_ISFINITE(l.vy) || !PX4_ISFINITE(l.vz) || !PX4_ISFINITE(l.az))) {
			perf_count(_invalid_nav);
			return false;
		}

		const auto stamp = a.timestamp_sample;
		const matrix::Quatd q{a.q[0], a.q[1], a.q[2], a.q[3]};

		if (!stamp || stamp != imu.timestamp_sample || hrt_elapsed_time(&stamp) > 2500
		    || imu.delta_angle_dt != 1250 || imu.delta_velocity_dt != 1250
		    || imu.delta_angle_clipping || imu.delta_velocity_clipping || !imu.accel_device_id || !imu.gyro_device_id
		    || !matrix::Vector3f{imu.delta_angle}.isAllFinite() || !matrix::Vector3f{imu.delta_velocity}.isAllFinite()
		    || !q.isAllFinite() || fabs(q.norm_squared() - 1.) > 1.e-5) {
			perf_count(_rejects);
			return false;
		}

		return true;
	}

	bool continuous(const vehicle_attitude_s &a, const vehicle_local_position_s &l, const vehicle_imu_s &imu) const
	{
		return a.timestamp_sample == _last.timestamp_sample + 1250 && sameEpoch(a, l, imu);
	}

	bool sameEpoch(const vehicle_attitude_s &a, const vehicle_local_position_s &l, const vehicle_imu_s &imu) const
	{
		return a.quat_reset_counter == _epoch && imu.accel_device_id == _last.accel_device_id
		       && imu.gyro_device_id == _last.gyro_device_id
		       && imu.accel_calibration_count == _last.accel_calibration_count
		       && imu.gyro_calibration_count == _last.gyro_calibration_count
		       && (!_nav || (l.ref_timestamp == _anchor.ref_timestamp && l.xy_reset_counter == _anchor.xy_reset_counter
				     && l.z_reset_counter == _anchor.z_reset_counter && l.vxy_reset_counter == _anchor.vxy_reset_counter
				     && l.vz_reset_counter == _anchor.vz_reset_counter && l.heading_reset_counter == _anchor.heading_reset_counter));
	}

	// Numerical recovery only. No retroactive motor markers or live allocation credit.
	bool recover(const vehicle_attitude_s &a, const vehicle_local_position_s &l, const vehicle_imu_s &imu)
	{
		const uint64_t gap = a.timestamp_sample - _last.timestamp_sample;

		if ((gap != 2500 && gap != 3750) || !sameEpoch(a, l, imu)) {
			return false;
		}

		for (unsigned i = 0; i < kty_control_history_s::ORB_QUEUE_LENGTH; ++i) {
			kty_control_history_s h{};

			if (!_history.update(&h)) {
				break;
			}

			if (h.imu.timestamp_sample <= _last.timestamp_sample) {
				continue;
			}

			if (h.imu.timestamp_sample >= a.timestamp_sample || h.timestamp != h.attitude.timestamp
			    || h.timestamp > a.timestamp || !valid(h.attitude, h.local, h.imu)
			    || !continuous(h.attitude, h.local, h.imu) || (_launched && !permitted(h.local))) {
				return false;
			}

			compute(h.attitude, h.local, h.imu, true);

			if (!_last.timestamp_sample) {
				return false;
			}

			if (continuous(a, l, imu)) {
				return true;
			}
		}

		return false;
	}

	void compute(const vehicle_attitude_s &a, const vehicle_local_position_s &l, const vehicle_imu_s &imu, bool history)
	{
		const auto stamp = a.timestamp_sample;
		matrix::Quatd q{a.q[0], a.q[1], a.q[2], a.q[3]};
		q.normalize();
		// NED/FRD to ENU/FLU; remove left yaw twist before passing tilt to the tracker.
		const matrix::Quatd aligned = matrix::Quatd{matrix::Euler<double>{0., 0., M_PI / 2.}}
					      * matrix::Quatd{q(0), q(1), -q(2), -q(3)};
		const double yaw = 2. * atan2(aligned(3), aligned(0));
		kty::QuadRateLoop::Sample s{};
		s.time_us = stamp;
		s.tilt = matrix::Quatd{matrix::Euler<double>{0., 0., -yaw}} * aligned;
		s.cosine = 1. - 2. * (q(1) * q(1) + q(2) * q(2));
		s.gyro = matrix::Vector3d{imu.delta_angle[0], -imu.delta_angle[1], -imu.delta_angle[2]} * 800.;
		const matrix::Vector3d dv{imu.delta_velocity[0], imu.delta_velocity[1], imu.delta_velocity[2]};
		s.up_acceleration = (-800. * q.rotateVector(dv)(2) - 9.80665) * 100.;
		kty::QuadRateLoop::AngleTarget t{};
		t.angles(2) = t.yaw = yaw;
		t.gain_scale = 1.;

		kty::HorizontalControl::Input xy{};
		kty::HeightControl::Input z{};

		if (_nav) {
			if (!_last.timestamp_sample) {
				_anchor = l;
				_yaw_goal = yaw;
			}

			xy.position = {100. * static_cast<double>(l.y), 100. * static_cast<double>(l.x)};
			xy.velocity = {100. * static_cast<double>(l.vy), 100. * static_cast<double>(l.vx)};
			xy.goal = {100. * static_cast<double>(_anchor.y), 100. * static_cast<double>(_anchor.x)};
			z.position = -100. * static_cast<double>(l.z);
			z.velocity = -100. * static_cast<double>(l.vz);
			z.acceleration = -100. * static_cast<double>(l.az);
			z.goal = z.home = -100. * static_cast<double>(_anchor.z);
			t.angles(2) = _yaw_goal;

			// Preserve the last ground allocation heading on liftoff, not the first navigation sample.
			if (_detect) {
				t.yaw_command = kty::AngleTracker::YawCommand::Lock;
				z.command = kty::HeightControl::Command::Continue;
				xy.command = kty::HorizontalControl::Command::Continue;
			}

			// Exercise the numerical airborne branch only after one ground allocation.
			// Flight uses the MAX detector, never this synthetic state.
			s.airborne = !_detect && _trace.allocation_time != 0;
			t.pre_rp = t.pre_yaw = s.airborne;
		}

		const bool authorized = _flight && !history && permitted(l);

		if (_launched && !history && !authorized) {
			interrupt();
			return;
		}

		if (authorized && !_launched) {
			z.command = kty::HeightControl::Command::Takeoff;
			z.goal = _height_cm;
		}

		using Spin = kty::QuadAllocation::Spin;

		if ((!_last.timestamp_sample && !_loop.reset(true, _nav, _nav, _detect, _x500 ? Spin::X500 : Spin::Reference))
		    || !_loop.stepAngles(s, t, _trace, _nav ? &z : nullptr, _nav ? &xy : nullptr)) {
			interrupt();
			perf_count(_rejects);
			return;
		}

		_last = imu;
		_epoch = a.quat_reset_counter;
		if (history) {
			perf_count(_historical);

			if (_trace.allocation_time == stamp) {
				perf_count(_missed);
			}

			return;
		}

		perf_count(_ticks);

		if (_trace.allocation_time == stamp) {
			if (_x500) {
				actuator_motors_s frame{};

				if (!kty::x500Shadow(_trace.allocation, stamp, hrt_absolute_time(), frame)) {
					interrupt();
					perf_count(_rejects);
					return;
				}

				if (_buffered) {
					uint64_t marker_time{};
					// The transport veto is mandatory even without diagnostic receipts.
					const auto gps_time = _gps_probe.copy(&_gps_report) ? _gps_report.timestamp : 0;
#if defined(KTY_SITL_RECEIPTS)
					kty_control_receipt_s receipt{};
					receipt.gps_timestamp[0] = gps_time;
					receipt.gps_generation[0] = _gps_probe.get_last_generation();
#endif

					// Transport veto: navigation may still reflect the preceding GPS generation.
					// A good report cannot establish validity. Never issue a live marker without a fix.
					const auto now = hrt_absolute_time();

					if (!gps_time || gps_time > now || now - gps_time > 2000000ULL
					    || _gps_report.timestamp_sample != gps_time || _gps_report.fix_type != 3
					    || !_gps_report.vel_ned_valid || _gps_report.satellites_used < 5) {
						interrupt();
						perf_count(_invalid_nav);
						return;
					}

					if (authorized) {
						_launched = true;

						if (now - gps_time > 250000 || _trace.flight.crash || !drive(frame)) {
							interrupt();
							return;
						}

						marker_time = frame.timestamp;

					} else if (_flight) {
						// No motor traffic before authorization. Only the numerical state is live.
						publishFlight(stamp);
						perf_count(_mapped);
						perf_count(_allocations);
						perf_count(_trace.flight.airborne ? _air : _ground);
						return;

					} else if (!publishStop(frame.timestamp_sample, &marker_time)) {
						interrupt();
						perf_count(_rejects);
						return;
					}

					publishFlight(stamp);
#if defined(KTY_SITL_RECEIPTS)
					sensor_gps_s after{};

					if (_gps_probe.copy(&after)) {
						receipt.gps_timestamp[1] = after.timestamp;
						receipt.gps_generation[1] = _gps_probe.get_last_generation();
					}

					receipt.timestamp = hrt_absolute_time();
					receipt.marker_timestamp = marker_time;
					receipt.sequence = ++_receipt_sequence;
					receipt.imu = imu;
					receipt.attitude = a;
					receipt.local = l;

					if (!_receipts.publish(receipt)) {
						perf_count(_receipt_errors);
					}
#endif
				}

				perf_count(_mapped);
			}

			perf_count(_allocations);

			if (_nav) {
				if (_detect) {
					perf_count(_trace.flight.airborne ? _air : _ground);

				} else {
					perf_count(s.airborne ? _holds : _seeds);
				}
			}
		}
	}

	uORB::SubscriptionCallbackWorkItem _att{this, ORB_ID(estimator_attitude)};
	uORB::SubscriptionCallbackWorkItem _local{this, ORB_ID(estimator_local_position)};
	vehicle_local_position_s _anchor{};
	double _yaw_goal{};
	bool _flight{}, _launched{}, _blocked{}, _disarmed_seen{};
	double _height_cm{};
	uORB::Subscription _status{ORB_ID(vehicle_status)};
	uORB::Subscription _armed{ORB_ID(actuator_armed)};
	uORB::Publication<actuator_motors_s> _drive{ORB_ID(actuator_motors)};
	uORB::Publication<vehicle_thrust_setpoint_s> _thrust{ORB_ID(vehicle_thrust_setpoint)};
	bool _history_ready{};
	bool _nav{}, _detect{}, _x500{}, _buffered{};
#if defined(KTY_SITL_RECEIPTS)
	uORB::Publication<kty_control_receipt_s> _receipts{ORB_ID(kty_control_receipt)};
#endif
	uORB::Publication<kty_flight_state_s> _flight_state{ORB_ID(kty_flight_state)};
	uORB::Subscription _gps_probe{ORB_ID(sensor_gps)};
	sensor_gps_s _gps_report{};
#if defined(KTY_SITL_RECEIPTS)
	uint32_t _receipt_sequence{};
#endif
	perf_counter_t _receipt_errors{perf_alloc(PC_COUNT, "shadow receipt errors")};
	uORB::Subscription _history{ORB_ID(kty_control_history)};
	perf_counter_t _split{perf_alloc(PC_COUNT, "shadow split reads")};
	perf_counter_t _historical{perf_alloc(PC_COUNT, "shadow history")};
	perf_counter_t _missed{perf_alloc(PC_COUNT, "shadow missed allocations")};
	uORB::Subscription _imu{ORB_ID(vehicle_imu)};
	vehicle_imu_s _last{};
	uint8_t _epoch{};
	kty::QuadRateLoop _loop{};
	kty::QuadRateLoop::Trace _trace{};
	perf_counter_t _mapped{perf_alloc(PC_COUNT, "x500 private frames")};
	perf_counter_t _ground{perf_alloc(PC_COUNT, "state ground")};
	perf_counter_t _air{perf_alloc(PC_COUNT, "state airborne")};
	perf_counter_t _seeds{perf_alloc(PC_COUNT, "nav seeds")};
	perf_counter_t _holds{perf_alloc(PC_COUNT, "nav holds")};
	perf_counter_t _invalid_nav{perf_alloc(PC_COUNT, "nav invalid")};
	perf_counter_t _ticks{perf_alloc(PC_COUNT, "shadow ticks")};
	perf_counter_t _allocations{perf_alloc(PC_COUNT, "shadow allocations")};
	perf_counter_t _rejects{perf_alloc(PC_COUNT, "shadow rejects")};
	perf_counter_t _breaks{perf_alloc(PC_COUNT, "shadow breaks")};
};

ModuleBase::Descriptor KtyControl::desc{spawn, unknown, usage};

extern "C" __EXPORT int kty_control_main(int argc, char *argv[])
{
	return ModuleBase::main(KtyControl::desc, argc, argv);
}
