#include "RpmCapture.hpp"
#include "RpmShadow.hpp"
#include "RpmModel.hpp"
#include <parameters/param.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/kty_rpm_model.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/micro_hal.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <drivers/drv_hrt.h>
#include <uORB/PublicationMulti.hpp>
#include <uORB/topics/kty_rpm_trace.h>
#if defined(KTY_CYCLE_TRACE)
#include "CycleTrace.hpp"
#endif

#if !defined(CONFIG_BUILD_FLAT) || defined(CONFIG_SMP)
#error KTY RPM snapshots require a single-core flat H743 image
#endif

class KtyRpm final : public ModuleBase, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;
	KtyRpm() : ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::lp_default) {}

	~KtyRpm() override
	{
		// Queued PublicationMulti instances otherwise stay advertised on stop.
		for (auto &pub : _pub) {
			if (pub.advertised()) { pub.unadvertise(); }
		}
	}

	static int spawn(int argc, char **)
	{
		if (argc != 1) { return PX4_ERROR; }

		auto *p = new KtyRpm;

		if (!p || !p->hasWorkQueue()) {
			delete p;
			return PX4_ERROR;
		}

		for (int i = 0; i < 4; ++i) {
			if (p->_pub[i].get_instance() != i) {
				delete p;
				return PX4_ERROR;
			}
		}

		float tau{};
		const param_t handle = param_find("KTY_MOT_TAU");
		if (handle != PARAM_INVALID && param_get(handle, &tau) == 0) {
			p->_model.configure(tau);
		}
		p->_estimate.advertise();
#if defined(KTY_CYCLE_TRACE)
		p->_cycles.advertise();
#endif
		p->_cursor = kty_dshot_trace.polls[0];
		desc.object.store(p);
		desc.task_id = task_id_is_work_queue;
		p->ScheduleOnInterval(4000);
		return PX4_OK;
	}

	static int unknown(int, char **) { return PX4_ERROR; }

	static int usage(const char *)
	{
		PRINT_MODULE_USAGE_NAME("kty_rpm", "estimator");
		PRINT_MODULE_USAGE_COMMAND("start");
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return 0;
	}

	int print_status() override
	{
		PX4_INFO("TIM1 RPM: polls %u, skipped %u, publish failures %u, steps %u",
			 _seen.load(), _lost.load(), _errors.load(), _steps.load());
		return PX4_OK;
	}

private:
	void Run() override
	{
		if (should_exit()) {
			_model.invalidate();
			publishModel();
			ScheduleClear();
			exit_and_cleanup(desc);
			return;
		}

		using Capture = kty::RpmCapture;
		const uint32_t latest = kty_dshot_trace.polls[0]; // aligned 32-bit hint only
		uint32_t left = Capture::distance(_cursor, latest);

		if (left > KTY_DSHOT_DEPTH) {
			_model.invalidate();
			_lost.fetch_add(left - KTY_DSHOT_DEPTH);
			_cursor = latest > KTY_DSHOT_DEPTH ? latest - KTY_DSHOT_DEPTH :
				  UINT32_MAX - (KTY_DSHOT_DEPTH - latest);
			left = KTY_DSHOT_DEPTH;
		}

		while (left--) {
			const uint32_t seq = Capture::next(_cursor);
			kty_rpm_trace_s d{};
			Capture capture{};
			// One bounded copy only; arithmetic, uORB and clock outside.
			const irqstate_t flags = px4_enter_critical_section();
			const bool ok = capture.copy(kty_dshot_trace, seq, d);
			px4_leave_critical_section(flags);

			if (!ok) {
				if (seq == latest) { break; } // give in-flight capture another pass

				_model.invalidate();
				_lost.fetch_add(1);
				_cursor = seq;
				continue;
			}

			_cursor = seq;
			_seen.fetch_add(1);
			d.timestamp = hrt_absolute_time();
			d.skipped = _lost.load();
			d.publish_errors = _errors.load();
			const uint16_t map = capture.validate(d);
			_model.input(d, map);
			_shadow.update(d, map);

			if (PX4_ISFINITE(d.apparent_tau_ms)) { _steps.fetch_add(1); }

			// Thin stationary eRPM only. Keep EDT, faults, and all moving data.
			if (d.output < 4 && d.result == KTY_BDSHOT_DECODED && d.packet_type == 0
			    && d.payload == 4095 && !d.drive) {
				if (d.timestamp < _idle[d.output]) { continue; }

				_idle[d.output] = d.timestamp + 1000000;
			}

			if (!_pub[d.output < 4 ? d.output : 0].publish(d)) { _errors.fetch_add(1); }
		}

		publishModel();
#if defined(KTY_CYCLE_TRACE)
		kty::cycle_trace.drain([] { return hrt_absolute_time(); }, _cycles);
#endif
	}

#if defined(KTY_CYCLE_TRACE)
	uORB::Publication<kty_cycle_trace_s> _cycles{ORB_ID(kty_cycle_trace)};
#endif

	void publishModel()
	{
		kty_rpm_model_s m{};
		_model.snapshot(m, hrt_absolute_time());
		if (!_estimate.publish(m)) { _errors.fetch_add(1); }
	}

	kty::RpmModel _model{};
	uORB::Publication<kty_rpm_model_s> _estimate{ORB_ID(kty_rpm_model)};
	kty::RpmShadow _shadow{};
	// Logger reads at most one queued sample per instance and iteration.
	uORB::PublicationMulti<kty_rpm_trace_s> _pub[4] {
		{ORB_ID(kty_rpm_trace)}, {ORB_ID(kty_rpm_trace)},
		{ORB_ID(kty_rpm_trace)}, {ORB_ID(kty_rpm_trace)}
	};
	px4::atomic<unsigned> _seen{0}, _lost{0}, _errors{0}, _steps{0};
	uint32_t _cursor{};
	uint64_t _idle[4]{};
};

ModuleBase::Descriptor KtyRpm::desc{spawn, unknown, usage};

extern "C" __EXPORT int kty_rpm_main(int argc, char *argv[])
{
	return ModuleBase::main(KtyRpm::desc, argc, argv);
}
