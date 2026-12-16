#include "Frame.hpp"
#include <drivers/drv_hrt.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <lib/perf/perf_counter.h>

class KtyEstimator final : public ModuleBase, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;
	KtyEstimator() : ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::INS1) {}
	~KtyEstimator() override
	{
		perf_free(_published);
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
		perf_print_counter(_published);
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
		sensor_combined_s sample{};

		if (_imu.update(&sample)) {
			_selection.update(&_ids);
			kty_imu_frame_s frame{};

			if (_builder.build(sample, _ids, _imu.get_last_generation(), hrt_absolute_time(), frame)
			    && _output.publish(frame)) {
				perf_count(_published);

			} else {
				perf_count(_invalid);
			}
		}
	}

	kty::FrameBuilder _builder;
	sensor_selection_s _ids{};
	uORB::Subscription _selection{ORB_ID(sensor_selection)};
	uORB::SubscriptionCallbackWorkItem _imu{this, ORB_ID(sensor_combined)};
	uORB::Publication<kty_imu_frame_s> _output{ORB_ID(kty_imu_frame)};
	perf_counter_t _published{perf_alloc(PC_COUNT, "kty: published")};
	perf_counter_t _invalid{perf_alloc(PC_COUNT, "kty: dropped")};
};

ModuleBase::Descriptor KtyEstimator::desc{spawn, unknown, usage};

extern "C" __EXPORT int kty_estimator_main(int argc, char *argv[])
{
	return ModuleBase::main(KtyEstimator::desc, argc, argv);
}
