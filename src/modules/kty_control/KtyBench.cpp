#include "BenchGrid.hpp"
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
		PX4_INFO("rejected tuples %u, timing %u", _rejected.load(), _timing.load());
		return PX4_OK;
	}

private:
	using Modes = kty::BenchModes;

	void clear()
	{
		_grid.clear();
		_active = false;
		_modes.clear();
	}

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
			const auto generation = _history.get_last_generation();
			const bool gap = _have_generation && generation != _generation + 1u;
			_generation = generation;
			_have_generation = true;
			code = gap ? 8 : process(hrt_absolute_time());

			if (code) {
				clear();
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

		if (code == 1) { clear(); }

		if (_history.updated()) { ScheduleNow(); }
		if (!code && (!_active || hrt_elapsed_time(&_last_bin) > kty::BenchGrid::max_age)) { code = 12; }

		_status.store(code);
		const uint64_t now = hrt_absolute_time();

		if (now - _log >= 1000000) {
			_log = now;
			debug_array_s d{};
			d.timestamp = now;
			d.id = 743;
			memcpy(d.name, "KTY_ESO", 8);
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

	unsigned process(uint64_t now)
	{
		const auto &a = _h.attitude;
		const auto &l = _h.local;
		const auto &imu = _h.imu;
		const uint64_t stamp = a.timestamp_sample;

		if (!stamp || stamp != l.timestamp_sample || stamp != imu.timestamp_sample
		    || stamp > _h.timestamp || _h.timestamp > now || now - stamp > kty::BenchGrid::max_age
		    || !_h.accel_end || _h.accel_end > imu.timestamp || imu.timestamp > _h.timestamp
		    || !imu.gyro_device_id || !imu.accel_device_id) { return 2; }

		if (imu.delta_angle_clipping || imu.delta_velocity_clipping || !l.heading_good_for_control) { return 9; }

		vehicle_status_s v{};
		manual_control_setpoint_s m{};

		// Arming alone neither interrupts observer history nor grants actuator authority.
		if (!_vehicle.copy(&v) || !v.timestamp || v.timestamp > now || now - v.timestamp > 1500000
		    || v.failsafe) { return 3; }

		if (!_manual.copy(&m) || !m.valid || !m.timestamp_sample || m.timestamp_sample > now
		    || now - m.timestamp_sample > 250000) { return 4; }

		const auto previous_mode = _mode;

		switch (v.nav_state) {
		case vehicle_status_s::NAVIGATION_STATE_STAB: _mode = Modes::Mode::Stabilized; break;
		case vehicle_status_s::NAVIGATION_STATE_ALTCTL: _mode = Modes::Mode::Altitude; break;
		case vehicle_status_s::NAVIGATION_STATE_POSCTL: _mode = Modes::Mode::Position; break;
		default: return 5;
		}

		if (previous_mode != _mode || _reset != a.quat_reset_counter || _xy != l.xy_reset_counter || _z != l.z_reset_counter
		    || _gyro != imu.gyro_device_id || _accel != imu.accel_device_id
		    || _gc != imu.gyro_calibration_count || _ac != imu.accel_calibration_count) {
			clear();
			_gc = imu.gyro_calibration_count;
			_ac = imu.accel_calibration_count;
			_reset = a.quat_reset_counter;
			_xy = l.xy_reset_counter;
			_z = l.z_reset_counter;
			_gyro = imu.gyro_device_id;
			_accel = imu.accel_device_id;
		}

		matrix::Quatd q{a.q[0], a.q[1], a.q[2], a.q[3]};

		if (!q.isAllFinite() || fabs(q.norm_squared() - 1.) > .001) { return 6; }

		q.normalize();
		const Modes::Nav nav{l.x, l.y, l.vx, l.vy, l.z, l.vz, l.az, l.xy_valid && l.v_xy_valid, l.z_valid && l.v_z_valid};

		if (_mode != Modes::Mode::Stabilized && !nav.z) { return 10; }
		if (_mode == Modes::Mode::Position && !nav.xy) { return 11; }

		const Modes::Pilot pilot{m.roll, m.pitch, m.yaw, m.throttle};

		if (!(fabs(pilot.roll) <= 1. && fabs(pilot.pitch) <= 1. && fabs(pilot.yaw) <= 1.
		      && fabs(pilot.throttle) <= 1.)) { return 4; }

		return _grid.push(imu, _h.accel_end, {q, nav}, now, [&](const kty::BenchGrid::Bin &bin) {
			return observe(bin, pilot);
		});
	}

	bool observe(const kty::BenchGrid::Bin &bin, const Modes::Pilot &pilot)
	{
		const auto &q = bin.pose.q;
		const auto aligned = matrix::Quatd{matrix::Euler<double>{0., 0., M_PI / 2.}}
				     * matrix::Quatd{q(0), q(1), -q(2), -q(3)};
		const double yaw = 2. * atan2(aligned(3), aligned(0));
		kty::QuadRateLoop::Sample s{};
		s.time_us = bin.end;
		s.tilt = matrix::Quatd{matrix::Euler<double>{0., 0., -yaw}} * aligned;
		s.cosine = 1. - 2. * (q(1) * q(1) + q(2) * q(2));
		s.gyro = matrix::Vector3d{bin.angle(0), -bin.angle(1), -bin.angle(2)} * 800.;
		const auto &dv = bin.velocity;
		s.up_acceleration = (-800. * q.rotateVector(dv)(2) - 9.80665) * 100.;
		if (!_modes.step(_mode, pilot, bin.pose.nav, s, yaw, _trace)) { return false; }

		_count.fetch_add(1);
		_last_bin = bin.end;
		_active = true;
		return true;
	}

	kty::BenchGrid _grid{};
	uint64_t _last_bin{};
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

ModuleBase::Descriptor KtyBench::desc{spawn, unknown, usage};

extern "C" __EXPORT int kty_control_main(int argc, char *argv[])
{
	return ModuleBase::main(KtyBench::desc, argc, argv);
}
