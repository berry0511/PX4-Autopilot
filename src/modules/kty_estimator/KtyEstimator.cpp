#include <matrix/math.hpp>
#include <uORB/topics/vehicle_imu.h>
#include <uORB/topics/sensor_selection.h>
#include <drivers/drv_hrt.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <lib/perf/perf_counter.h>

class KtyEstimator final : public ModuleBase, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;
	KtyEstimator() : ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::INS1) {}
	~KtyEstimator() override
	{
		perf_free(_accepted);
		perf_free(_invalid);
	}

	static int spawn(int, char **)
	{
		auto *instance = new KtyEstimator();

		if (instance) {
			desc.object.store(instance);
			desc.task_id = task_id_is_work_queue;

			if (instance->_imu.registerCallback()) {
				instance->ScheduleNow();
				return PX4_OK;
			}

			desc.object.store(nullptr);
			desc.task_id = -1;
			delete instance;
		}

		return PX4_ERROR;
	}

	int print_status() override
	{
		PX4_INFO("input shadow only; no navigation output");
		perf_print_counter(_accepted);
		perf_print_counter(_invalid);
		return 0;
	}

	static int usage(const char *)
	{
		PRINT_MODULE_USAGE_NAME("kty_estimator", "estimator");
		PRINT_MODULE_USAGE_COMMAND("start");
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return 0;
	}

	static int unknown(int, char **) { usage(nullptr); return PX4_ERROR; }

private:
	void Run() override
	{
		if (should_exit()) {
			_imu.unregisterCallback();
			ScheduleClear();
			exit_and_cleanup(desc);
			return;
		}

		ScheduleDelayed(50000);
		if (_selection.update(&_ids)) {
			_reselect = true;
		}

		const auto now = hrt_absolute_time();

		if (!_ids.timestamp || _ids.timestamp > now || !_ids.gyro_device_id || !_ids.accel_device_id) {
			_restart = true;
			return;
		}

		// Never assume instance zero or combine sensors from different IMUs.
		if (_reselect) {
			_restart = true;

			for (uint8_t i = 0; i < ORB_MULTI_MAX_INSTANCES; ++i) {
				uORB::Subscription sub{ORB_ID(vehicle_imu), i};
				vehicle_imu_s candidate{};

				if (sub.copy(&candidate) && candidate.gyro_device_id == _ids.gyro_device_id
				    && candidate.accel_device_id == _ids.accel_device_id && _imu.ChangeInstance(i)) {
					_reselect = false;
					break;
				}
			}

			if (_reselect) {
				return;
			}
		}

		vehicle_imu_s imu{};
		const auto generation = _imu.get_last_generation();

		if (!_imu.update(&imu)) {
			return;
		}

		_reselect = imu.gyro_device_id != _ids.gyro_device_id || imu.accel_device_id != _ids.accel_device_id;
		const matrix::Vector3f delta{imu.delta_angle};
		const auto received = hrt_absolute_time();
		constexpr uint32_t max_age_us = 100000; // Input diagnostics only.

		if (_reselect || imu.timestamp_sample <= _last.timestamp_sample || imu.timestamp_sample > received
		    || received - imu.timestamp_sample > max_age_us || !imu.delta_angle_dt || imu.delta_angle_dt > max_age_us
		    || !imu.delta_velocity_dt || imu.delta_velocity_dt > max_age_us
		    || imu.delta_angle_clipping || imu.delta_velocity_clipping
		    || !delta.isAllFinite() || !matrix::Vector3f{imu.delta_velocity}.isAllFinite()) {
			_restart = true;
			perf_count(_invalid);
			return;
		}

		if (_restart || _imu.get_last_generation() != generation + 1u
		    || imu.gyro_calibration_count != _last.gyro_calibration_count
		    || imu.accel_calibration_count != _last.accel_calibration_count
		    || imu.timestamp_sample - _last.timestamp_sample > 2ULL * imu.delta_angle_dt) {
			_q = matrix::Quatf{};
		}

		// Already integrated over the sample interval; do not multiply by dt again.
		_q += _q.derivative1(delta);
		const float norm = _q.norm();
		_restart = !PX4_ISFINITE(norm) || norm <= 0.f;

		if (!_restart) {
			_q /= norm;
		}

		_last = imu;
		perf_count(_restart ? _invalid : _accepted);
	}

	matrix::Quatf _q{};
	vehicle_imu_s _last{};
	bool _restart{true};
	bool _reselect{true};
	sensor_selection_s _ids{};
	uORB::Subscription _selection{ORB_ID(sensor_selection)};
	uORB::SubscriptionCallbackWorkItem _imu{this, ORB_ID(vehicle_imu)};
	perf_counter_t _accepted{perf_alloc(PC_COUNT, "kty: accepted")};
	perf_counter_t _invalid{perf_alloc(PC_COUNT, "kty: dropped")};
};

ModuleBase::Descriptor KtyEstimator::desc{spawn, unknown, usage};

extern "C" __EXPORT int kty_estimator_main(int argc, char *argv[])
{
	return ModuleBase::main(KtyEstimator::desc, argc, argv);
}
