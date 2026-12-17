#include "QuadRateLoop.hpp"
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
		perf_free(_ticks);
		perf_free(_allocations);
		perf_free(_rejects);
		perf_free(_breaks);
	}

	static int spawn(int argc, char **)
	{
		if (argc != 1) {
			return PX4_ERROR;
		}

		auto *p = new KtyControl();

		if (p) {
			desc.object.store(p);
			desc.task_id = task_id_is_work_queue;

			if (p->_att.registerCallback()) {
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
		PX4_INFO("ground shadow only; no actuator interface");
		perf_print_counter(_ticks);
		perf_print_counter(_allocations);
		perf_print_counter(_rejects);
		perf_print_counter(_breaks);
		return 0;
	}

	static int usage(const char *)
	{
		PRINT_MODULE_USAGE_NAME("kty_control", "controller");
		PRINT_MODULE_USAGE_COMMAND("start");
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return 0;
	}

	static int unknown(int, char **) { usage(nullptr); return PX4_ERROR; }

private:
	void interrupt()
	{
		if (_last.timestamp_sample) {
			perf_count(_breaks);
			_last = {};
			_trace = {};
		}
	}

	void Run() override
	{
		if (should_exit()) {
			_att.unregisterCallback();
			ScheduleClear();
			exit_and_cleanup(desc);
			return;
		}

		ScheduleDelayed(10000);
		vehicle_attitude_s a{};

		if (!_att.update(&a)) {
			if (_last.timestamp_sample && hrt_elapsed_time(&_last.timestamp_sample) > 10000) {
				interrupt();
			}

			return;
		}

		vehicle_imu_s imu{};
		const auto stamp = a.timestamp_sample;
		matrix::Quatd q{a.q[0], a.q[1], a.q[2], a.q[3]};

		if (!_imu.copy(&imu) || !stamp || stamp != imu.timestamp_sample || hrt_elapsed_time(&stamp) > 2500
		    || imu.delta_angle_dt != 1250 || imu.delta_velocity_dt != 1250
		    || imu.delta_angle_clipping || imu.delta_velocity_clipping || !imu.accel_device_id || !imu.gyro_device_id
		    || !q.isAllFinite() || fabs(q.norm_squared() - 1.) > 1.e-5) {
			interrupt();
			perf_count(_rejects);
			return;
		}

		if (_last.timestamp_sample && (stamp != _last.timestamp_sample + 1250 || a.quat_reset_counter != _epoch
					       || imu.accel_device_id != _last.accel_device_id || imu.gyro_device_id != _last.gyro_device_id
					       || imu.accel_calibration_count != _last.accel_calibration_count
					       || imu.gyro_calibration_count != _last.gyro_calibration_count)) {
			interrupt();
		}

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

		if ((!_last.timestamp_sample && !_loop.reset(true)) || !_loop.stepAngles(s, t, _trace)) {
			interrupt();
			perf_count(_rejects);
			return;
		}

		_last = imu;
		_epoch = a.quat_reset_counter;
		perf_count(_ticks);

		if (_trace.allocation_time == stamp) {
			perf_count(_allocations);
		}
	}

	uORB::SubscriptionCallbackWorkItem _att{this, ORB_ID(estimator_attitude)};
	uORB::Subscription _imu{ORB_ID(vehicle_imu)};
	vehicle_imu_s _last{};
	uint8_t _epoch{};
	kty::QuadRateLoop _loop{};
	kty::QuadRateLoop::Trace _trace{};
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
