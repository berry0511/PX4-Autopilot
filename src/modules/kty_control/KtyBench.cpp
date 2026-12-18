#include "BenchModes.hpp"
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <drivers/drv_hrt.h>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/Publication.hpp>
#include <uORB/topics/kty_control_history.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/debug_array.h>

// H743 bench-only entry. No actuator, thrust, torque or arming publisher.
class KtyBench final : public ModuleBase, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;
	KtyBench() : ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::INS2) {}

	static int spawn(int argc, char **)
	{
		if (argc != 1) { return PX4_ERROR; }

		auto *p = new KtyBench;

		if (!p) { return PX4_ERROR; }

		desc.object.store(p);
		desc.task_id = task_id_is_work_queue;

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
		PX4_INFO("H743 bench only; no motors. ESO samples %u, status %u", unsigned(_count.load()), unsigned(_status.load()));
		return PX4_OK;
	}

private:
	using Modes = kty::BenchModes;

	void Run() override
	{
		if (should_exit()) {
			_history.unregisterCallback();
			ScheduleClear();
			exit_and_cleanup(desc);
			return;
		}

		ScheduleDelayed(20000);
		unsigned code = 1;

		// Coalesced callbacks can leave the oldest entry permanently behind.
		// Consume only actual pairs. Never extend their freshness window.
		for (unsigned i = 0; i < kty_control_history_s::ORB_QUEUE_LENGTH && _history.update(&_h); ++i) {
			code = process(hrt_absolute_time());

			if (code) {
				_modes.clear();
				++_rejected;
			}
		}

		if (code == 1) { _modes.clear(); }

		if (_history.updated()) { ScheduleNow(); }
		_status.store(code);
		const uint64_t now = hrt_absolute_time();

		if (now - _log >= 100000) {
			_log = now;
			debug_array_s d{};
			d.timestamp = now;
			d.id = 743;
			memcpy(d.name, "KTY_ESO", 8);
			d.data[0] = float(code);
			d.data[1] = float(_count.load());
			d.data[2] = float(_h.imu.delta_angle_dt);
			d.data[3] = float(_mode);
			d.data[9] = float(_rejected);

			if (!code) {
				for (unsigned i = 0; i < 3; ++i) {
					d.data[4 + i] = float(_trace.axes[i].disturbance);
				}

				d.data[7] = float(_trace.vertical.acceleration);
				d.data[8] = float(_trace.vertical.hover);
			}

			_debug.publish(d);
		}
	}

	unsigned process(uint64_t now)
	{
		const auto &a = _h.attitude;
		const auto &l = _h.local;
		const auto &imu = _h.imu;
		const uint64_t stamp = a.timestamp_sample;

		if (!stamp || stamp != l.timestamp_sample || stamp != imu.timestamp_sample
		    || stamp > _h.timestamp || _h.timestamp > now || now - stamp > 2500
		    || imu.delta_angle_dt != 1250 || imu.delta_velocity_dt != 1250
		    || imu.delta_angle_clipping || imu.delta_velocity_clipping || !l.heading_good_for_control) { return 2; }

		vehicle_status_s v{};
		manual_control_setpoint_s m{};

		// Arming alone neither interrupts observer history nor grants actuator authority.
		if (!_vehicle.copy(&v) || !v.timestamp || v.timestamp > now || now - v.timestamp > 1500000
		    || v.failsafe) { return 3; }

		if (!_manual.copy(&m) || !m.valid || !m.timestamp_sample || m.timestamp_sample > now
		    || now - m.timestamp_sample > 250000) { return 4; }

		switch (v.nav_state) {
		case vehicle_status_s::NAVIGATION_STATE_STAB: _mode = Modes::Mode::Stabilized; break;
		case vehicle_status_s::NAVIGATION_STATE_ALTCTL: _mode = Modes::Mode::Altitude; break;
		case vehicle_status_s::NAVIGATION_STATE_POSCTL: _mode = Modes::Mode::Position; break;
		default: return 5;
		}

		if (_reset != a.quat_reset_counter || _xy != l.xy_reset_counter || _z != l.z_reset_counter
		    || _gyro != imu.gyro_device_id || _accel != imu.accel_device_id) {
			_modes.clear();
			_reset = a.quat_reset_counter;
			_xy = l.xy_reset_counter;
			_z = l.z_reset_counter;
			_gyro = imu.gyro_device_id;
			_accel = imu.accel_device_id;
		}

		matrix::Quatd q{a.q[0], a.q[1], a.q[2], a.q[3]};

		if (!q.isAllFinite() || fabs(q.norm_squared() - 1.) > .001) { return 6; }

		q.normalize();
		const auto aligned = matrix::Quatd{matrix::Euler<double>{0., 0., M_PI / 2.}}
				     * matrix::Quatd{q(0), q(1), -q(2), -q(3)};
		const double yaw = 2. * atan2(aligned(3), aligned(0));
		kty::QuadRateLoop::Sample s{};
		s.time_us = stamp;
		s.tilt = matrix::Quatd{matrix::Euler<double>{0., 0., -yaw}} * aligned;
		s.cosine = 1. - 2. * (q(1) * q(1) + q(2) * q(2));
		s.gyro = matrix::Vector3d{imu.delta_angle[0], -imu.delta_angle[1], -imu.delta_angle[2]} * 800.;
		const matrix::Vector3d dv{imu.delta_velocity[0], imu.delta_velocity[1], imu.delta_velocity[2]};
		s.up_acceleration = (-800. * q.rotateVector(dv)(2) - 9.80665) * 100.;
		const Modes::Nav nav{l.x, l.y, l.vx, l.vy, l.z, l.vz, l.az, l.xy_valid && l.v_xy_valid, l.z_valid && l.v_z_valid};

		if (_mode != Modes::Mode::Stabilized && !nav.z) { return 10; }
		if (_mode == Modes::Mode::Position && !nav.xy) { return 11; }

		if (!_modes.step(_mode, {m.roll, m.pitch, m.yaw, m.throttle}, nav, s, yaw, _trace)) { return 7; }

		_count.store(_count.load() + 1);
		return 0;
	}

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
	uint32_t _gyro{}, _accel{}, _rejected{};
	uint8_t _reset{}, _xy{}, _z{};
};

ModuleBase::Descriptor KtyBench::desc{spawn, unknown, usage};

extern "C" __EXPORT int kty_control_main(int argc, char *argv[])
{
	return ModuleBase::main(KtyBench::desc, argc, argv);
}
