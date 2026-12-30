#include <lib/kty/N10DeviceTypes.hpp>
#include <lib/sensor_calibration/Utilities.hpp>
#include <lib/kty/Timing.hpp>
#include "AidedTilt.hpp"
#include "MagneticInputs.hpp"
#include "MagneticPeak.hpp"
#include "HeadingNotice.hpp"
#include <uORB/topics/kty_mag_status.h>
#include <uORB/topics/actuator_armed.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/kty_vertical_status.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/sensors_status.h>
#include <lib/conversion/rotation.h>
#include <drivers/drv_sensor.h>
#include <lib/drivers/device/Device.hpp>
#include "HeadingFrames.hpp"
#include "MotionHeading.hpp"
#include <world_magnetic_model/geo_mag_declination.h>
#include "PvtInput.hpp"
#include "PvtLever.hpp"
#include "PositionTrack.hpp"
#include "NavigationErrors.hpp"
#include "NavigationOutput.hpp"
#include "NavigationCycle.hpp"
#include "ImpactRecovery.hpp"
#include <uORB/topics/vehicle_air_data.h>
#include <uORB/topics/kty_imu.h>
#include <uORB/topics/kty_flight_state.h>
#include "ImuHandover.hpp"
#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2) && !defined(KTY_SIM_IMU)
# define KTY_DUAL_IMU
#endif
#if defined(CONFIG_ARCH_BOARD_PX4_SITL) || defined(KTY_H743_SIH) || defined(KTY_H743_HITL)
#if defined(KTY_SITL_RECEIPTS)
#include <uORB/topics/kty_estimator_receipt.h>
#endif
#include <drivers/drv_sensor.h>
#include <uORB/topics/sensor_gps.h>
#endif
#include "PositionSelection.hpp"
#include <uORB/topics/kty_gnss_pvt.h>
#include "TrackingDifferentiator.hpp"
#include "GyroHistory.hpp"
#include "HeadingSelection.hpp"
#include <cstring>
#include <float.h>
#include <lib/geo/geo.h>
#include <lib/parameters/param.h>
#include <uORB/topics/vehicle_imu.h>
#include <uORB/topics/vehicle_magnetometer.h>
#include <uORB/topics/sensor_selection.h>
#include <drivers/drv_hrt.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <lib/perf/perf_counter.h>
#include <systemlib/mavlink_log.h>

class KtyEstimator final : public ModuleBase, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;
	explicit KtyEstimator(orb_id_t input) :
		ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::INS1), _imu(this, input) {}
	~KtyEstimator() override
	{
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
		perf_free(_caught);
#endif
		delete _output;
		delete _errors;
		delete _mid;
		delete _history;
		perf_free(_epochs);
		perf_free(_tracking);
		perf_free(_accepted);
		perf_free(_invalid);
	}

	static int spawn(int argc, char **argv)
	{
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
		const bool vehicle = argc == 2 && strcmp(argv[1], "-v") == 0;

		const bool gazebo = vehicle || (argc == 2 && strcmp(argv[1], "-g") == 0);
		const bool output = gazebo || (argc == 2 && strcmp(argv[1], "-n") == 0);
#elif defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
		const bool output = argc == 2 && strcmp(argv[1], "-b") == 0;
#else
		constexpr bool output = false;
#endif
		const bool feedback = output || (argc == 2 && strcmp(argv[1], "-f") == 0);
		const bool history = feedback || (argc == 2 && strcmp(argv[1], "-d") == 0);

		if (!history && argc != 1) {
			return usage(nullptr);
		}

		orb_id_t input = ORB_ID(vehicle_imu);
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
		if (vehicle) {
			input = ORB_ID(kty_imu);
		}
#elif defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
		input = ORB_ID(kty_imu);

#endif
		auto *instance = new KtyEstimator(input);

		if (instance) {
			if (param_get(param_find("KTY_ACC_TD4P"), &instance->_gain) != PX4_OK
			    || param_get(param_find("KTY_MAG_TD4P"), &instance->_mag_gain) != PX4_OK
			    || !PX4_ISFINITE(instance->_mag_gain) || instance->_mag_gain < .01f || instance->_mag_gain > 2.f
			    || param_get(param_find("KTY_ACC_CORR_P"), &instance->_p) != PX4_OK
			    || param_get(param_find("KTY_ACC_CORR_I"), &instance->_i) != PX4_OK
			    || !PX4_ISFINITE(instance->_i) || instance->_i < 0.f || instance->_i > 1.f
			    || param_get(param_find("KTY_ACC_ERR_MAX"), &instance->_limit) != PX4_OK
			    || param_get(param_find("KTY_GYR_ERR_MAX"), &instance->_gyro_limit) != PX4_OK
			    || !PX4_ISFINITE(instance->_gyro_limit) || instance->_gyro_limit < 0.f || instance->_gyro_limit > 3.14f
			    || !PX4_ISFINITE(instance->_p) || instance->_p < 0.f || instance->_p > 5.f
			    || !PX4_ISFINITE(instance->_limit) || instance->_limit < 0.f || instance->_limit > 3.14f
			    || !PX4_ISFINITE(instance->_gain) || instance->_gain < .01f || instance->_gain > 2.f) {
				PX4_ERR("invalid KTY estimator parameters");
				delete instance;
				return PX4_ERROR;
			}

			int32_t mode{};

			if (param_get(param_find("SENS_MAG_MODE"), &mode) != PX4_OK
			    || param_get(param_find("KTY_MAG0_ID"), &instance->_fields.ids[0]) != PX4_OK
			    || param_get(param_find("KTY_MAG1_ID"), &instance->_fields.ids[1]) != PX4_OK
			    || param_get(param_find("KTY_MAG2_ID"), &instance->_fields.ids[2]) != PX4_OK
			    || (mode != 0 && mode != 1) || !instance->_fields.valid(mode == 1)) {
				PX4_ERR("invalid KTY magnetic bindings or sensor mode");
				delete instance;
				return PX4_ERROR;
			}

			instance->_mag_count = mode == 1 ? 1 : 4;
			instance->startBindings();

			if (history) {
				// The simulation adapter owns its binding and geometry. Do not
				// load, reinterpret or overwrite physical receiver parameters.
#if defined(KTY_H743_SIH) || defined(KTY_H743_HITL)
				instance->_simulated_gps = true;
#elif defined(CONFIG_ARCH_BOARD_PX4_SITL)
				instance->_simulated_gps = gazebo;
#if defined(KTY_SITL_RECEIPTS)
				if (vehicle) {
					instance->_input_receipts.advertise();
				}
#endif
#endif
#if defined(CONFIG_ARCH_BOARD_PX4_SITL) || defined(KTY_H743_SIH) || defined(KTY_H743_HITL)
				const bool physical = !instance->_simulated_gps;
#else
				constexpr bool physical = true;
#endif
				if (physical && !instance->configurePvt()) {
					PX4_ERR("invalid N10 PVT binding or geometry");
					delete instance;
					return PX4_ERROR;
				}

				if (!physical || instance->_positions[0].device
#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
				    || output
#endif
				   ) {
					instance->_mid = new kty::AccMidHistory;

					if (!instance->_mid) {
						PX4_ERR("acceleration history allocation failed");
						delete instance;
						return PX4_ERROR;
					}
				}

				if (feedback && !instance->_mid) {
					PX4_ERR("feedback requires a configured PVT receiver");
					delete instance;
					return PX4_ERROR;
				}

				if (feedback) {
					instance->_errors = new kty::NavigationErrors;

					if (!instance->_errors) {
						PX4_ERR("navigation history allocation failed");
						delete instance;
						return PX4_ERROR;
					}

					auto &g = instance->_errors->gains;

					if (param_get(param_find("KTY_XY_POS_FIL"), &g.xy_pos_fil) != PX4_OK
					    || param_get(param_find("KTY_Z_POS_FIL"), &g.z_pos_fil) != PX4_OK
					    || param_get(param_find("KTY_XY_VEL_FIL"), &g.xy_vel_fil) != PX4_OK
					    || param_get(param_find("KTY_Z_VEL_FIL"), &g.z_vel_fil) != PX4_OK
					    || param_get(param_find("KTY_Z_S_KP"), &g.z_s) != PX4_OK
					    || param_get(param_find("KTY_Z_V_KP"), &g.z_v) != PX4_OK
					    || param_get(param_find("KTY_XY_S_KP"), &g.xy_s) != PX4_OK
					    || param_get(param_find("KTY_XY_V_KP"), &g.xy_v) != PX4_OK
					    || !g.valid()) {
						PX4_ERR("invalid KTY navigation parameters");
						delete instance;
						return PX4_ERROR;
					}
				}

#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
				if (output) {
					instance->_output = new kty::NavigationOutput(true);

					if (!instance->_output) {
						delete instance;
						return PX4_ERROR;
					}
				}
#elif defined(CONFIG_ARCH_BOARD_PX4_SITL)
				if (output) {
					instance->_output = new kty::NavigationOutput(vehicle);


					if (!instance->_output) {
						delete instance;
						return PX4_ERROR;
					}
				}

#endif
				instance->_feedback = feedback;
				instance->_history = new kty::GyroHistory;

				if (!instance->_history) {
					PX4_ERR("gyro history allocation failed");
					delete instance;
					return PX4_ERROR;
				}
			}

			desc.object.store(instance);
			desc.task_id = task_id_is_work_queue;

#ifdef KTY_DUAL_IMU
			int32_t voter{};
			if (param_get(param_find("SENS_IMU_MODE"), &voter) != PX4_OK || !instance->_secondary.registerCallback()) {
				desc.object.store(nullptr);
				desc.task_id = -1;
				delete instance;
				return PX4_ERROR;
			}
			instance->_external_vote = voter != 0;
#endif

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
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
		PX4_INFO("Gazebo GPS: %s; estimator aliases: %s", _simulated_gps ? "on" : "off", _output ? "on" : "off");
		perf_print_counter(_caught);
		PX4_INFO("PVT flight reports: %u fresh, %u airborne", _flight_reports.load(), _air_reports.load());
		PX4_INFO("vehicle navigation: %s", _output && _output->vehicle_enabled ? "on" : "off");
#else
		PX4_INFO("vehicle navigation: %s", _output ? "enabled" : "disabled");
#endif
		PX4_INFO("mag startup: %s; raw/filtered %d/%d mG, seed slot %d, health %d, retries %u",
			 magReason(_mag_reason.load()), _mag_raw.load(), _mag_filtered.load(), _mag_initial.load(),
			 _mag_health.load(), _mag_retries.load());
		PX4_INFO("TD4 base %.3f", (double)_gain);
		PX4_INFO("gyro history: %s", _history ? "enabled" : "off");

		if (_errors) {
			const auto &g = _errors->gains;
			PX4_INFO("NAV poles %.3f %.3f %.3f %.3f", (double)g.xy_pos_fil, (double)g.z_pos_fil,
				 (double)g.xy_vel_fil, (double)g.z_vel_fil);
			PX4_INFO("NAV gains %.3f %.3f %.3f %.3f", (double)g.z_s, (double)g.z_v, (double)g.xy_s, (double)g.xy_v);
		}

		PX4_INFO("IMU resets: queue %u, raw %u, time %u, calibration %u, selection %u, other %u; heading slot %d",
			 _queue_gap.load(), _raw_gap.load(), _time_gap.load(), _cal_change.load(), _source_change.load(),
			 _other.load(), (int)_slot.load());
		perf_print_counter(_epochs);
		perf_print_counter(_tracking);
		perf_print_counter(_accepted);
		perf_print_counter(_invalid);
		return 0;
	}

	static int usage(const char *)
	{
		PRINT_MODULE_USAGE_NAME("kty_estimator", "estimator");
		PRINT_MODULE_USAGE_COMMAND("start");
		PRINT_MODULE_USAGE_PARAM_FLAG('d', "Probe PVT and gyro history", true);
#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
		PRINT_MODULE_USAGE_PARAM_FLAG('b', "H743: publish KTY navigation; no actuator authority", true);
#endif
		PRINT_MODULE_USAGE_PARAM_FLAG('f', "Ground diagnostics with continuous PVT feedback, no publication", true);
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
		PRINT_MODULE_USAGE_PARAM_FLAG('v', "x500 SITL: mirror KTY navigation to vehicle topics", true);
		PRINT_MODULE_USAGE_PARAM_FLAG('g', "SITL estimator aliases using only native simulated GPS for PVT", true);
		PRINT_MODULE_USAGE_PARAM_FLAG('n', "SITL navigation probe on estimator aliases only", true);
#endif
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return 0;
	}

	static int unknown(int, char **) { usage(nullptr); return PX4_ERROR; }

private:
	kty::HeadingFrames _frames{};
	px4::atomic<unsigned> _queue_gap{0}, _raw_gap{0}, _time_gap{0}, _cal_change{0}, _source_change{0}, _other{0};
	px4::atomic<int> _slot{-1};
#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
	uint64_t _accel_end{};
	static constexpr bool buffered() { return true; }
#endif

	using Startup = kty::MagneticInputs::Startup;
	Startup _mag_start{};
	uORB::Subscription _boot_status_sub{ORB_ID(vehicle_status)};
	vehicle_status_s _boot_status{};
	orb_advert_t _mag_log{};
	px4::atomic<int> _mag_reason{-1}, _mag_raw{0}, _mag_filtered{0}, _mag_initial{-1}, _mag_health{-100};
	px4::atomic<unsigned> _mag_retries{0};
	bool _mag_warned{};
	uORB::Subscription _mag_params{ORB_ID(parameter_update)};
	uORB::Publication<kty_mag_status_s> _mag_debug{ORB_ID(kty_mag_status)};
	kty::HeadingNotice _notice{};
	uint64_t _next_notice{}, _next_mag_debug{};
	int _reported_slot{-2};
	bool _reported_aid{};

	// Cache CAL metadata, not sensor values. PX4 owns correction, rotation
	// and primary voting. A CAL index is not a MAX role or a uORB instance.
	uORB::Subscription _mag_control{ORB_ID(vehicle_control_mode)};
	uORB::Subscription _mag_status{ORB_ID(sensors_status_mag)};

	struct Calibration {
		int32_t id{}, rotation{-1};
		float angles[3]{}, level[3]{};
		uint64_t after{};
		bool external{}, valid{}, pending{}, drain{}, discard{};
	} _bindings[4]{}, _synthetic{};

	bool _mode_matches{}, _sim_cal_seen{};
	uint64_t _disarmed_since{}, _first_cycle{}, _ground_cycle{};

	// A deliberate module stop does not stop VehicleMagnetometer. Keep
	// only configuration provenance across the singleton's lifecycle,
	// never measurements, heading, scores or evidence of being grounded.
	struct MountSnapshot {
		Calibration records[4]{}, sim{};
		bool saved{}, sim_cal_seen{};
		int count{};
	};

	static MountSnapshot &lastMount()
	{
		static MountSnapshot snapshot{};
		return snapshot;
	}

	void saveBindings()
	{
		auto &saved = lastMount();

		for (int n = 0; n < 4; ++n) { saved.records[n] = _bindings[n]; }

		saved.sim = _synthetic;
		saved.sim_cal_seen = _sim_cal_seen;
		saved.count = _mag_count;
		saved.saved = true;
	}

	void startBindings()
	{
		const auto &saved = lastMount();

		if (saved.saved) {
			const auto restore = [&](Calibration &c, const Calibration &old) {
				c = old;
				c.pending |= c.drain || saved.count != _mag_count;
			};

			for (int n = 0; n < 4; ++n) { restore(_bindings[n], saved.records[n]); }

			restore(_synthetic, saved.sim);
			_sim_cal_seen = saved.sim_cal_seen;
		}

		checkBindings(!saved.saved);
	}

	// VehicleMagnetometer loads parameters BEFORE refreshing flag_armed.
	// Require two distinct completed native runs following disarm before
	// trusting a notification. Status is not a rotation acknowledgement.
	void observeMagGround(uint64_t now, uint64_t mode_stamp, bool armed, uint64_t cycle)
	{
		if (armed || !mode_stamp || mode_stamp > now || now - mode_stamp > 1000000 || !groundedForHeading()) {
			_disarmed_since = _first_cycle = _ground_cycle = 0;

			for (auto &c : _bindings) {
				if (c.drain) { c.pending = true; }
			}

			if (_synthetic.drain) { _synthetic.pending = true; }


			return;
		}

		if (!_disarmed_since) { _disarmed_since = now; }

		if (cycle > _disarmed_since && cycle <= now) {
			if (!_first_cycle) {
				_first_cycle = cycle;

			} else if (cycle > _first_cycle && !_ground_cycle) {
				_ground_cycle = cycle;
			}
		}
	}

	static bool simulatedMag(uint32_t id)
	{
#if defined(CONFIG_ARCH_BOARD_PX4_SITL) || defined(KTY_H743_SIH) || defined(KTY_H743_HITL)
		device::Device::DeviceId dev{};
		dev.devid = id;
		return dev.devid_s.bus_type == device::Device::DeviceBusType_SIMULATION
		       && dev.devid_s.devtype == DRV_MAG_DEVTYPE_MAGSIM;
#else
		(void)id;
		return false;
#endif
	}

	void checkBindings(bool boot, uint64_t notification = 0)
	{
		const auto read = [](int slot, const char *key, auto *out) {
			char name[20]{};
			snprintf(name, sizeof(name), "CAL_MAG%c_%s", '0' + slot, key);
			const param_t h = param_find(name);
			return h != PARAM_INVALID && param_get(h, out) == PX4_OK;
		};

		const auto get = [](const char *name, auto *out) {
			const param_t h = param_find(name);
			return h != PARAM_INVALID && param_get(h, out) == PX4_OK;
		};
		const auto now = hrt_absolute_time();
		const bool ground = _ground_cycle && _ground_cycle < notification && notification <= now;
		int32_t mode{}, board{};
		const bool mode_ok = get("SENS_MAG_MODE", &mode) && mode == (_mag_count == 1 ? 1 : 0);
		const bool board_ok = get("SENS_BOARD_ROT", &board) && board >= 0 && board < ROTATION_MAX;
		float level[3]{};
		const bool level_ok = get("SENS_BOARD_X_OFF", &level[0]) && get("SENS_BOARD_Y_OFF", &level[1])
				      && get("SENS_BOARD_Z_OFF", &level[2]) && PX4_ISFINITE(level[0])
				      && PX4_ISFINITE(level[1]) && PX4_ISFINITE(level[2]);

		const auto refresh = [&](Calibration &prev, Calibration &c) {
			memcpy(c.level, level, sizeof(level));
			c.valid &= level_ok && mode_ok;
			const bool changed = c.id != prev.id || c.valid != prev.valid || c.rotation != prev.rotation
					     || memcmp(c.angles, prev.angles, sizeof(c.angles))
					     || memcmp(c.level, prev.level, sizeof(c.level));

			if (boot || changed || (prev.pending && ground)) {
				c.pending = !boot && !ground;
				// Mirror the native parameter subscription interval. Rotation
				// alone neither increments calibration_count nor clears sums.
				c.after = boot ? 0 : now + 1000000;
				c.drain = !boot;
				prev = c;
			}
		};

		_mode_matches = mode_ok;
		Calibration sim{};
		sim.rotation = board;
		sim.valid = board_ok;
		refresh(_synthetic, sim);

		int32_t ids[4]{};
		bool complete = true;

		for (int n = 0; n < 4; ++n) {
			complete &= read(n, "ID", &ids[n]);
		}

		for (int n = 0; n < 4; ++n) {
			Calibration c{};
			int32_t priority{};
			c.id = ids[n];
			bool saved = complete && c.id > 0;

			for (int j = 0; j < 4; ++j) {
				if (j != n && ids[j] == c.id) { saved = false; }
			}

			device::Device::DeviceId dev{};
			dev.devid = static_cast<uint32_t>(c.id);
			const auto type = dev.devid_s.bus_type;
			c.external = saved && calibration::DeviceExternal(dev.devid);
			_sim_cal_seen |= simulatedMag(dev.devid);
			c.valid = saved && type > device::Device::DeviceBusType_UNKNOWN && type <= device::Device::DeviceBusType_MAVLINK
				  && (type != device::Device::DeviceBusType_SIMULATION || simulatedMag(dev.devid))
				  && read(n, "PRIO", &priority) && priority != 0 && read(n, "ROT", &c.rotation);

			if (c.valid && c.external) {
				c.valid = c.rotation >= 0 && (c.rotation < ROTATION_MAX || c.rotation == ROTATION_CUSTOM)
					  && read(n, "ROLL", &c.angles[0]) && read(n, "PITCH", &c.angles[1])
					  && read(n, "YAW", &c.angles[2]) && PX4_ISFINITE(c.angles[0])
					  && PX4_ISFINITE(c.angles[1]) && PX4_ISFINITE(c.angles[2]);

			} else if (c.valid) {
				c.rotation = board;
				c.valid = board_ok;
			}

			refresh(_bindings[n], c);
		}
	}

	// Return only unambiguous, enabled device records. Simulators may
	// publish their native synthetic device without a physical CAL slot.
	bool magRole(uint32_t id, uint64_t stamp, int &role, bool report = false)
	{
		Calibration *match = nullptr;

		for (auto &c : _bindings) {
			if (id == static_cast<uint32_t>(c.id)) {
				if (match) { return false; }

				match = &c;
			}
		}

		if (!match && !_sim_cal_seen && simulatedMag(id)) { match = &_synthetic; }

		if (!_mode_matches || !match || !match->valid || match->pending || stamp <= match->after) {
			return false;
		}

		if (match->drain) {
			if (report) {
				// Discard the first full publication boundary after the interval.
				// Its native accumulation may straddle a rotation change.
				match->discard = true;
				match->pending = !_ground_cycle;
			}

			return false;
		}

		// In primary mode slot zero is the legacy single-stream diagnostic.
		// Never infer the physical INS role from a bus or a priority.
		role = _mag_count == 1 ? 0 : (match->external ? 1 : 2);
		return true;
	}

	// A discarded observation cannot be used as a vector, but its
	// instance still owns that identity for the ordinary history window.
	struct Owner {
		uint64_t stamp{};
		uint32_t id{};
	} _mag_owners[4]{};

	void routeMag(uint64_t now)
	{
		_fields.blocked = 0;

		if (_fields.configured()) {
			for (int i = 0; i < 3; ++i) {
				const uint32_t id = _fields.ids[i];
				int unused{};

				if (id && !magRole(id, now, unused)) { _fields.blocked |= 1u << i; }
			}
		}

		for (auto &id : _fields.automatic) { id = 0; }

		for (int n = 0; n < 4; ++n) {
			auto &r = _fields.reports[n];
			int role{};

			auto &owner = _mag_owners[n];

			if (n >= _mag_count || !r.device_id || !r.timestamp_sample || r.timestamp_sample > now
			    || now - r.timestamp_sample > 2000000) {
				r = {};
				continue;
			}

			owner = {r.timestamp_sample, r.device_id};

			if (!magRole(r.device_id, r.timestamp_sample, role, true)) {
				r = {};
				continue;
			}

			if (!_fields.configured()) { _fields.automatic[role] = r.device_id; }
		}

		unsigned occupied = 0;

		for (const auto &owner : _mag_owners) {
			int role{};

			if (!owner.id || owner.stamp > now || now - owner.stamp > 2000000 || !magRole(owner.id, now, role)) {
				continue;
			}

			if (_fields.configured()) {
				for (role = 0; role < 3 && static_cast<uint32_t>(_fields.ids[role]) != owner.id; ++role) {}

				if (role == 3) { continue; }
			}

			const unsigned bit = 1u << role;
			_fields.blocked |= occupied & bit;
			occupied |= bit;
		}

		// Complete the drain only after examining every instance. Otherwise
		// a duplicate ID at a slightly later timestamp can escape this pass.
		const auto finish = [now](Calibration &c) {
			if (c.discard) {
				c.after = now;
				c.discard = c.drain = false;
			}
		};

		for (auto &c : _bindings) { finish(c); }

		finish(_synthetic);
	}

	uORB::Subscription _north_arm{ORB_ID(actuator_armed)};
	uORB::Subscription _north_land{ORB_ID(vehicle_land_detected)};
	bool _site_checked{};
	float _declination{NAN}, _dip{NAN}, _strength{NAN};

	void updateNorth(double dt)
	{
		if (!_output || !_output->vehicle_enabled || _frames.dao_connected) { return; }

		// One site per IMU epoch and simulated binding. No model lookup on unqualified packets,
		// no resetting the reference on receiver dropouts.
		const auto &slot = _positions[0];
		const auto &fix = slot.result;

		if (!_site_checked && fix.available && slot.receipt && slot.state.last
		    && slot.fresh(hrt_absolute_time()) && fabs(fix.lat) <= 90. && fabs(fix.lon) <= 180.) {
			const float lat = static_cast<float>(fix.lat);
			const float lon = static_cast<float>(fix.lon);
			_dip = get_mag_inclination_degrees(lat, lon);
			_strength = get_mag_strength_gauss(lat, lon);
			_site_checked = true;
			if (kty::HeadingFrames::continuousCell(lat, lon, get_mag_declination_degrees)
			    && fabsf(_dip) < 85.f && _strength > 0.f && PX4_ISFINITE(_strength)) {
				_declination = get_mag_declination_degrees(lat, lon);
			}
		}

		if (!PX4_ISFINITE(_declination) || fabs(double(_declination) - _frames.declination_deg) < 1.e-8) { return; }

		_boot_status_sub.update(&_boot_status);
		actuator_armed_s arm{};
		vehicle_land_detected_s land{};

		if (_boot_status.arming_state != vehicle_status_s::ARMING_STATE_DISARMED
		    || !_boot_status.timestamp || hrt_elapsed_time(&_boot_status.timestamp) > 1250000
		    || !_north_land.copy(&land) || !land.timestamp || hrt_elapsed_time(&land.timestamp) > 1250000
		    || !land.landed || land.freefall || !_north_arm.copy(&arm)
		    || !arm.timestamp || hrt_elapsed_time(&arm.timestamp) > 1250000
		    || arm.armed || arm.armed_time || arm.termination || arm.kill || arm.in_esc_calibration_mode) {
			return;
		}

		_frames.alignNorth(_declination, dt, true);
	}

	void reportHeading(uint64_t now)
	{
		if (!_output || !_output->vehicle_enabled || now < _next_notice) { return; }

		_next_notice = now + 50000;
		_boot_status_sub.update(&_boot_status);
		const auto &l = _output->l;
		const bool live = l.timestamp && now >= l.timestamp && now - l.timestamp <= 250000;
		using Notice = kty::HeadingNotice;

		// Plain text (no trailing tab) is also visible to clients without event metadata.
		switch (_notice.update(now, _boot_status, live && l.heading_good_for_control, live && l.xy_valid && l.v_xy_valid)) {
		case Notice::Lost: mavlink_log_warning(&_mag_log, "KTY: heading aid lost; check compass"); break;
		case Notice::Restored: mavlink_log_info(&_mag_log, "KTY: heading aid restored"); break;
		case Notice::Altitude: mavlink_log_critical(&_mag_log, "KTY: Position to Altitude; NO XY HOLD"); break;
		case Notice::Descend: mavlink_log_critical(&_mag_log, "KTY: Position to Descend; NO XY HOLD"); break;
		case Notice::Recovered: mavlink_log_info(&_mag_log, "KTY: Position mode restored"); break;
		default: break;
		}

		const int selected = _frames.selection.selected;

		const bool aided = live && l.heading_good_for_control;
		if (now < _next_mag_debug && selected == _reported_slot && aided == _reported_aid) { return; }
		_reported_aid = aided;

		_reported_slot = selected;
		_next_mag_debug = now + 500000;
		kty_mag_status_s d{};
		d.timestamp = now;
		d.model_valid = PX4_ISFINITE(_declination);
		d.declination_deg = _declination;
		d.applied_declination_deg = static_cast<float>(_frames.declination_deg);
		d.expected_dip_deg = _dip;
		d.expected_ga = _strength;
		d.motion_ned_deg = float(-_frames.motion_enu * (180. / M_PI));
		d.motion_residual_rad = float(_motion.residual);
		d.motion_weight = float(_motion.weight);
		d.imu_jerk_xy = float(_motion.imu_rate);
		d.pvt_jerk_xy = float(_motion.pvt_rate);
		d.motion_updates = _motion.updates;
		d.last_motion_sample = _motion.last_update;
		d.selected = static_cast<int8_t>(selected);
		d.health = _frames.health;
		d.heading_aided = aided;
		d.seed_slot = static_cast<int8_t>(_frames.initial);
		d.xy_valid = live && l.xy_valid && l.v_xy_valid;
		d.last_heading_aid = _output->last_heading_aid;

		using Mag = kty_mag_status_s;

		for (int i = 0; i < 3; ++i) {
			const auto &slot = _fields.slots[i];
			const auto &m = slot.sample;
			const auto &v = m.magnetometer_ga;
			d.requested_id[i] = static_cast<uint32_t>(_fields.ids[i]);
			d.device_id[i] = m.device_id;
			d.timestamp_sample[i] = m.timestamp_sample;
			d.field_ga[i] = matrix::Vector3f{v[0], v[1], v[2]}.norm();
			d.tracked_ga[i] = float(slot.tracker.value.norm());
			d.dip_deg[i] = NAN;

			if (slot.initialized && !slot.stale && m.timestamp_sample && !(_fields.blocked & (1u << i))
			    && d.tracked_ga[i] > 0.f) {
				const auto field = _alignment.rotateVector(slot.tracker.value);
				d.dip_deg[i] = float(atan2(field(2), hypot(field(0), field(1))) * (180. / M_PI));
			}
			d.score[i] = float(slot.score);
			d.score_timestamp_sample[i] = slot.score_timestamp_sample;
			d.spread_deg_s[i] = float((slot.high - slot.low) * (180. / M_PI));
			d.strength_rate_ga_s[i] = float(slot.strength_rate);
			d.calibration_count[i] = m.calibration_count;

			if (_fields.blocked & (1u << i)) {
				d.reason[i] = Mag::BLOCKED;

			} else if (!m.timestamp_sample) {
				d.reason[i] = Mag::MISSING;

			} else if (slot.stale) {
				d.reason[i] = Mag::STALE;

			} else if (!slot.initialized) {
				d.reason[i] = Mag::INITIALIZING;

			} else if (selected == i) {
				d.reason[i] = Mag::SELECTED;

			} else {
				d.reason[i] = slot.score <= .4 ? Mag::LOW_SCORE : Mag::ALTERNATE;
			}
		}

		if (_fields.blocked & (1u << 1)) { _mag_peak.clear(); }

		_mag_peak.expire(now, kty::Timing::progress_limit_us);
		_mag_peak.report(d);
		_mag_debug.publish(d);
	}

	static const char *magReason(int value)
	{
		switch (value) {
		case Startup::Ready: return "tracking";
		case Startup::NoField: return "missing/stale field";
		case Startup::Strength: return "outside 300-900 mG";
		case Startup::Authority: return "need verified disarmed state";
		case Startup::Changed: return "unstable input";
		case Startup::Settling: return "qualifying field";
		case Startup::Tilt: return "waiting for tilt";
		default: return "not scanned";
		}
	}

	bool coldStart() const { return _output && _output->vehicle_enabled && !_output->published_epoch; }

	bool groundedForHeading()
	{
		actuator_armed_s arm{};
		vehicle_land_detected_s land{};
		_boot_status_sub.update(&_boot_status);
		return _north_arm.copy(&arm) && _north_land.copy(&land)
		       && Startup::grounded(hrt_absolute_time(), _boot_status, arm, land);
	}

	bool readyForScan(const matrix::Quatd &integral, bool tilt)
	{
		const bool restart = !coldStart();
		const bool ground = groundedForHeading();
		_mag_start.noteArming(_boot_status);

		if (restart || _mag_start.armed_once) {
			_mag_start.waiting = true;
		}

		const auto reason = restart && !ground ? _mag_start.wait(Startup::Authority) :
				    _mag_start.check(_fields.slots, _alignment, integral, hrt_absolute_time(), _boot_status, tilt,
						    ground, _frames.initial_scan_done);
		_mag_reason.store(reason);
		const auto milliGauss = [](double v) { return v >= 0. && v < 1000. ? static_cast<int>(v * 1000. + .5) : -1; };
		_mag_raw.store(milliGauss(_mag_start.raw));
		_mag_filtered.store(milliGauss(_mag_start.filtered));

		if (reason == Startup::Ready) {
			return true;
		}

		// A field can fail after seeding but before first aid. Discard the
		// entire unpublished prediction epoch, not just its heading score.
		if (_frames.initial_scan_done) {
			_restart = true;
			_mag_retries.fetch_add(1);
		}

		return false;
	}

	// The absolute heading refinement is independent of magnetic aid
	// selection. Motion restores health, never the magnetic aid timestamp.
	void refineNorth(uint64_t sample, double dt, const matrix::Vector3d &specific)
	{
		const auto &track = _position_tracks[0];
		const auto &slot = _positions[0];
		const auto now = hrt_absolute_time();
		if (!_output || !_output->vehicle_enabled || !_mid || !_frames.initial_scan_done
		    || !track.group || !usablePvt(0) || track.epoch != slot.epoch || track.stamp != slot.state.last
		    || !(_accuracy[0][1] > 0.f && _accuracy[0][1] <= .5f)) {
			_motion.interrupt();
			return;
		}

		actuator_armed_s arm{};
		vehicle_land_detected_s land{};
		const bool live = sample <= now && now - sample <= kty::Timing::pair_age_us
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
				  && !_backlog && !_imu.updated()
#endif
				  ;
		const bool flying = _north_arm.copy(&arm) && arm.timestamp && arm.timestamp <= now && now - arm.timestamp <= 1250000
				    && arm.armed && arm.armed_time && arm.armed_time < sample && !arm.kill && !arm.termination
				    && !arm.force_motor_stop && !arm.in_esc_calibration_mode
				    && _north_land.copy(&land) && land.timestamp && land.timestamp <= now && now - land.timestamp <= 1250000
				    && !land.landed && !land.maybe_landed && !land.ground_contact && !land.freefall;
		_motion.observe(_frames, sample, track.started, dt, track.delay,
				{specific(1) * 100., specific(0) * 100., 0.}, track.stamp, track.previous, flying, live);
	}

	// Magnetic residuals stay in the pre-absolute frame.
	void trackHeading(uint64_t sample, double dt, uint32_t gyro_us, uint32_t accel_us)
	{
		kty::HeadingSelection::Source sources[kty::HeadingSelection::count]{};
		unsigned mask = 0;

		double previous[3]{};
		bool scored_peak_slot = false;
		const int selection_before = _frames.selection.selected;

		for (int i = 0; i < 3; ++i) {
			auto &slot = _fields.slots[i];

			if (slot.stale && slot.initialized) {
				// Carry the frame change, not the measurement, through a
				// short gap. Leave the source unusable and freeze its score.
				previous[i] = slot.last_angle;
				mask |= 1u << i;
				continue;
			}

			if (!slot.sample.timestamp_sample || slot.stale) {
				continue;
			}

			const auto field = _alignment.rotateVector(slot.tracker.value);

			if (!field.isAllFinite() || hypot(field(0), field(1)) <= 1.e-6) {
				slot.initialized = false;
				continue;
			}

			if (!slot.initialized) {
				// Vehicle initialization uses only the slot qualified by readyForScan().
				// Diagnostics without that gate retain the original first-slot scan.
				if (!_frames.initial_scan_done && !_frames.magnetic_seeded
				    && (_mag_start.index < 0 || _mag_start.index == i)) {
					const double yaw = atan2(-field(1), field(0));
					_frames.seedMagnetic(yaw, field.norm());
					_frames.initial = i;
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
					PX4_INFO("mag seed %llu %.9g health %d", (unsigned long long)sample, yaw, (int)_frames.health);
#endif
				}

				slot.last_angle = 0.;
				slot.low = -10.;
				slot.high = 10.;
				slot.last_strength = .6;
				slot.score = -1000.;
				slot.initialized = true;
				continue;
			}

			const auto corrected = _frames.correction.rotateVector(field);
			const double residual = atan2(corrected(1), corrected(0));
			const double prior_angle = slot.last_angle;
			const double prior_low = slot.low, prior_high = slot.high;
			slot.updateScore(residual, field.norm(), dt);

			if (i == 1 && !(_fields.blocked & (1u << 1))) {
				const double diff = residual - prior_angle;
				const double expansion = kty::MagneticPeak::growth(diff, prior_low, prior_high, dt);
				_mag_peak.observe(sample, gyro_us, accel_us, slot.sample.device_id, slot.sample.calibration_count,
						  slot.tracker.value, _alignment, diff, expansion);
				const auto *latest = _history ? _history->latest() : nullptr;
				_mag_peak.scored(sample, slot.pending_stamp, latest ? latest->time_us : 0, slot.sample.timestamp_sample,
						 selection_before, prior_low, prior_high, slot.low, slot.high, slot.score, expansion);
				scored_peak_slot = true;
			}

			sources[i] = {slot.score, residual};
			previous[i] = slot.last_angle;
			mask |= 1u << i;
		}

		if (!scored_peak_slot) { _mag_peak.clear(); }

		if (!_frames.initial_scan_done) {
			// MS_AttitudeHeading 0x3194: no retry, including the no-magnetometer path.
			_frames.initial_scan_done = true;
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
			PX4_INFO("heading scan %llu initial %d", (unsigned long long)sample, _frames.initial);
#endif
			return;
		}

		const bool slam[2]{};
		kty::TrackingDifferentiator *td[2]{}; // Magnetic inputs only; no baseline slots in mask.
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
		const int prior = _frames.selection.selected;
		const bool connected = _frames.dao_connected;
#endif
		[[maybe_unused]] const double delta = _frames.step(sources, dt, false, slam, previous, td, mask);

		if (scored_peak_slot) {
			_mag_peak.selected(sample, _fields.slots[1].pending_stamp != 0, selection_before, _frames.selection.selected);
		}

		for (int i = 0; i < 3; ++i) {
			if (mask & (1u << i)) {
				_fields.slots[i].last_angle = previous[i];
			}
		}

#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
		if (prior != _frames.selection.selected) {
			PX4_INFO("heading switch %d to %d first %d delta %.9g", prior, _frames.selection.selected,
				 (int)(!connected && _frames.dao_connected), delta);
		}
#endif
	}

	kty::MotionHeading _motion{};
	kty::AccMidHistory *_mid{};
	kty::PositionSelection _position_selection{};
	bool _selected_latched{};
	static constexpr int first_gps_slot = 6;
	kty::PositionTrack _position_tracks[2]{};
	kty::PvtLever _arms[2]{};
	kty::PvtLever::PriorAlignment _prior_alignment{};
	uint64_t _qualified_alignment{};
	kty::PvtInput _positions[2]{};
	uORB::Subscription _pvt{ORB_ID(kty_gnss_pvt)};

	uORB::Subscription _flight_state{ORB_ID(kty_flight_state)};

	bool pvtAirborne(uint64_t now)
	{
		// Only post-allocation MAX evidence from this IMU epoch can relax
		// accuracy retention. Missing or withdrawn evidence is not flight.
		kty_flight_state_s state{};
		const bool fresh = _output && _flight_state.copy(&state)
				   && kty::PvtInput::freshFlight(state.timestamp_sample, state.timestamp, _epoch,
						   _last.timestamp_sample, now);
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
		_flight_reports.fetch_add(fresh);
		_air_reports.fetch_add(fresh && state.airborne);
#endif
		return fresh && state.airborne;
	}

	// Resolve once, before consuming any PVT. Never bind by arrival order or
	// follow another receiver when the configured port goes silent.
	static int32_t configuredN10()
	{
#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2) && defined(CONFIG_DRIVERS_GNSS_KTY_N10)
		int32_t config{};

		if (param_get(param_find("KTY_N10_CFG"), &config) != PX4_OK) { return 0; }

		// H743 ports from px4_boardconfig.h; values are PX4 serial profile
		// indices (Tools/serial/generate_config.py), not physical bus numbers.
		const char *path = nullptr;

		switch (config) {
		case 6: path = CONFIG_BOARD_SERIAL_URT6; break;

		case 101: path = CONFIG_BOARD_SERIAL_TEL1; break;

		case 102: path = CONFIG_BOARD_SERIAL_TEL2; break;

		case 103: path = CONFIG_BOARD_SERIAL_TEL3; break;

		case 104: path = CONFIG_BOARD_SERIAL_TEL4; break;

		case 201: path = CONFIG_BOARD_SERIAL_GPS1; break;

		case 202: path = CONFIG_BOARD_SERIAL_GPS2; break;

		case 300: path = CONFIG_BOARD_SERIAL_RC; break;

		default: return 0;
		}

		const int bus = kty::n10SerialBus(path);

		if (bus < 0) { return 0; }

		device::Device::DeviceId id{};
		id.devid_s.bus_type = device::Device::DeviceBusType_SERIAL;
		id.devid_s.bus = static_cast<uint8_t>(bus);
		id.devid_s.devtype = DRV_GPS_DEVTYPE_N10;
		return static_cast<int32_t>(id.devid);
#else
		return 0;
#endif
	}

	bool configurePvt()
	{
		auto &normal = _positions[0].device;
		const bool ok = param_get(param_find("KTY_PVT_STD_ID"), &normal) == PX4_OK
		       && param_get(param_find("KTY_PVT_STD_X"), &_arms[0].forward) == PX4_OK
		       && param_get(param_find("KTY_PVT_STD_Y"), &_arms[0].left) == PX4_OK
		       && param_get(param_find("KTY_PVT_STD_Z"), &_arms[0].up) == PX4_OK
		       && normal >= -1;

		if (ok && normal == -1) { normal = configuredN10(); }

		for (const auto &arm : _arms) {
			if (!PX4_ISFINITE(arm.forward) || !PX4_ISFINITE(arm.left) || !PX4_ISFINITE(arm.up)) {
				return false;
			}
		}

		return ok;
	}

#if defined(CONFIG_ARCH_BOARD_PX4_SITL) || defined(KTY_H743_SIH) || defined(KTY_H743_HITL)
	bool _simulated_gps{};
#if defined(KTY_SITL_RECEIPTS)
	uORB::Publication<kty_estimator_receipt_s> _input_receipts{ORB_ID(kty_estimator_receipt)};
	kty_estimator_receipt_s _receipt{};
	uint32_t _receipt_sequence{};

	void recordInputs(uint64_t sample)
	{
		if (!_receipt.gps_timestamp && !_receipt.mag_timestamp && sample != _epoch) {
			return;
		}

		_receipt.timestamp = hrt_absolute_time();
		_receipt.timestamp_sample = sample;
		_receipt.epoch = _epoch;
		_receipt.sequence = ++_receipt_sequence;
		_receipt.imu_sequence = _sequence;
		_input_receipts.publish(_receipt);
		_receipt = {};
	}
#endif

#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
	px4::atomic<unsigned> _flight_reports{0}, _air_reports{0};
#endif
	uORB::Subscription _sim_gps{ORB_ID(sensor_gps)};

	// Only board-local sample/receipt clocks are comparable. In particular,
	// HIL_GPS.time_usec is not a board clock, even if it is numerically close.
	uint64_t _last_sim_sample{};

	bool validSimStamp(const sensor_gps_s &g, uint64_t now) const
	{
#if defined(KTY_H743_HITL)
		const uint64_t sample = g.timestamp_sample ? g.timestamp_sample : g.timestamp;
#else
		const uint64_t sample = g.timestamp_sample;
#endif
		return sample && sample >= _epoch && sample > _last_sim_sample && sample <= g.timestamp
		       && g.timestamp <= now && now - sample <= 250000;
	}

	static bool simulatedDevice(uint32_t device_id)
	{
		device::Device::DeviceId id{};
		id.devid = device_id;
#if defined(KTY_H743_HITL)
		constexpr auto bus = device::Device::DeviceBusType_MAVLINK;
#else
		constexpr auto bus = device::Device::DeviceBusType_SIMULATION;
#endif
		return id.devid_s.bus_type == bus && id.devid_s.devtype == DRV_GPS_DEVTYPE_SIM;
	}

	// PX4 reports the solution class; the receiver model consumes UBX
	// fixType=3, gnssFixOK, diffSoln and carrSoln, not the PX4 enum.
	static uint8_t simFixFlags(uint8_t fix)
	{
		switch (fix) {
		case sensor_gps_s::FIX_TYPE_3D: return 1;
		case sensor_gps_s::FIX_TYPE_RTCM_CODE_DIFFERENTIAL: return 3;
		case sensor_gps_s::FIX_TYPE_RTK_FLOAT: return 3 | (1 << 6);
		case sensor_gps_s::FIX_TYPE_RTK_FIXED: return 3 | (2 << 6);
		default: return 0;
		}
	}

	void updateSimGps()
	{
		auto &slot = _positions[0];
		sensor_gps_s g{};
		const bool updated = _sim_gps.update(&g);
		const auto now = hrt_absolute_time();
		slot.expire(now);

		if (updated) {
			if (_output) {
				_output->gps = nullptr;
			}

#if defined(KTY_SITL_RECEIPTS)
			if (buffered()) {
				_receipt.gps_timestamp = g.timestamp;
				_receipt.gps_read = now;
			}
#endif

			const uint8_t flags = simFixFlags(g.fix_type);

			if (!simulatedDevice(g.device_id) || !validSimStamp(g, now) ||
			    g.timestamp <= slot.receipt || !flags || !g.vel_ned_valid ||
			    !(g.s_variance_m_s >= 0.f && PX4_ISFINITE(g.s_variance_m_s)) ||
			    !(fabs(g.latitude_deg) <= 90. && fabs(g.longitude_deg) <= 180. &&
			      fabsf(g.altitude_msl_m) <= 2.e6f && fabsf(g.vel_n_m_s) <= 2.e6f &&
			      fabsf(g.vel_e_m_s) <= 2.e6f && fabsf(g.vel_d_m_s) <= 2.e6f &&
			      g.eph > 0.f && g.eph <= 2.e6f && g.epv > 0.f && g.epv <= 2.e6f)) {
				slot.resetTracking();

			} else {
				// One simulated receiver, no cross-device history. Identity changes
				// start a new qualification interval, not an immediate takeover.
				if (g.device_id != static_cast<uint32_t>(slot.device)) {
					slot = {};
					slot.device = static_cast<int32_t>(g.device_id);
					slot.epoch = g.timestamp;
					// Recheck the site after qualification. Never reset the
					// applied heading or bypass disarmed north alignment.
					_site_checked = false;
					_declination = _dip = _strength = NAN;
					_position_tracks[0] = {};
					_gate[0] = {};
					_gate[0].resetImu(_epoch);
					_peer[0] = {};
					_slot_data[0] = {};
				}

				kty_gnss_pvt_s p{};
				p.device_id = g.device_id;
				p.receiver_epoch = slot.epoch > _epoch ? slot.epoch : _epoch;
				p.timestamp = g.timestamp;
				p.has_pvt = true;
				p.fix_type = 3;
				p.flags = flags;
				p.num_sv = g.satellites_used;
				p.latitude_e7 = lround(g.latitude_deg * 1.e7);
				p.longitude_e7 = lround(g.longitude_deg * 1.e7);
				p.altitude_msl_mm = lround(static_cast<double>(g.altitude_msl_m) * 1000.);
				p.velocity_ned_mm_s[0] = lround(static_cast<double>(g.vel_n_m_s) * 1000.);
				p.velocity_ned_mm_s[1] = lround(static_cast<double>(g.vel_e_m_s) * 1000.);
				p.velocity_ned_mm_s[2] = lround(static_cast<double>(g.vel_d_m_s) * 1000.);
				p.h_acc_mm = lround(static_cast<double>(g.eph) * 1000.);
				p.v_acc_mm = lround(static_cast<double>(g.epv) * 1000.);
				_last_sim_sample = g.timestamp_sample ? g.timestamp_sample : g.timestamp;
				_accuracy[0][0] = g.eph;
				_accuracy[0][1] = g.s_variance_m_s;
				slot.delay = kty::PvtInput::simulationDelay(g.timestamp_sample, g.timestamp);
				slot.observe(p, now, _epoch, false, pvtAirborne(now), g.timestamp_sample);
				_impact_quality = !g.system_error && g.jamming_state <= 1 && g.spoofing_state <= 1
						  && g.epv <= 3.f && g.s_variance_m_s > 0.f && g.s_variance_m_s <= .5f;
			}
		}

		if (!slot.result.available || (_position_tracks[0].epoch && _position_tracks[0].xyz != slot.result.xyz)) {
			_position_tracks[0] = {};
		}
	}

#endif

	void updatePvt()
	{
#if defined(KTY_H743_SIH) || defined(KTY_H743_HITL)
		if (_simulated_gps) {
			updateSimGps();
			return;
		}
#elif defined(CONFIG_ARCH_BOARD_PX4_SITL)
		if (_simulated_gps) {
			if (!_backlog) {
				updateSimGps();
			}

			return;
		}

#endif
		auto &slot = _positions[0];
		auto &arm = _arms[0];
		auto &track = _position_tracks[0];

		for (unsigned i = 0; i < kty_gnss_pvt_s::ORB_QUEUE_LENGTH; ++i) {
			const auto generation = _pvt.get_last_generation();
			kty_gnss_pvt_s packet{};

			if (!_pvt.update(&packet)) {
				break;
			}

			// A queue skip may hide a packet from our receiver even when
			// the next visible packet is unrelated or a duplicate. Do not
			// differentiate offsets across that unknown interval.
			const bool gap = _pvt.get_last_generation() != generation + 1u;

			if (gap && arm.configured()) {
				arm.clear();
			}

			if (!slot.device || packet.device_id != static_cast<uint32_t>(slot.device)) {
				continue;
			}

			if (gap) { ++_z_log.pvt_gaps; }
			const auto prior = slot.state.last;
			const uint64_t now = hrt_absolute_time();
			// Physical N10 uses the MAX M10 trust distances, not generic Ublox.
			slot.observe(packet, now, _epoch, false, pvtAirborne(now), 0, true);
			if (slot.state.last != prior && slot.state.last == packet.timestamp) {
				_accuracy[0][0] = static_cast<float>(packet.h_acc_mm) * .001f;
				_accuracy[0][1] = static_cast<float>(packet.s_acc_mm_s) * .001f;
			}

			if (!slot.result.available || gap || (track.epoch && track.xyz != slot.result.xyz)) {
				track = {};
			}

			if (!slot.state.last || _initialization != tilt_aligned || !_frames.magnetic_seeded) {
				arm.clear();

			} else if (arm.configured() && prior != slot.state.last) {
				const auto receipt = slot.state.last;
				const auto latest = _last.timestamp_sample;
				const bool use_prior = _prior_alignment.usable(receipt, latest, gap);
				const auto stamp = use_prior ? _prior_alignment.sample : latest;
				if (!_qualified_alignment || _qualified_alignment != latest) {
					arm.clear();
				} else {
					arm.update(slot, *_history, use_prior ? _prior_alignment.rotation : _frames.attitude(_alignment), stamp, gap);
				}
				_z_log.pair_receipt = receipt;
				_z_log.pair_latest = latest;
				_z_log.pair_alignment = stamp;
				_z_log.pair_gyro = arm.gyro_stamp;
				if (receipt < latest && !use_prior) { ++_z_log.pair_late_rejects; }
				if (use_prior && arm.ready) { ++_z_log.pair_recoveries; }
				if (!arm.ready) { ++_z_log.pair_rejects; }
			}
		}

		slot.expire(hrt_absolute_time());

		if (!slot.state.last) {
			arm.clear();
		}
	}

	void trackPositions(uint64_t sample, double dt)
	{
		// Gyro-relative FRD to the initial Z-up basis, before tilt or heading correction.
		_mid->push(sample, kty::accMid(_acc.value));

		for (unsigned j = 0; j < 2; ++j) {
			const auto &slot = _positions[j];
			const auto &r = slot.result;
			const auto &arm = _arms[j];
			auto &track = _position_tracks[j];

			if (!r.available || (arm.configured() && (!arm.ready || arm.stamp != slot.state.last))) {
				if (track.epoch) {
					track = {};
				}

				continue;
			}

			// Preserve the receiver session during a short gap, but do
			// not advance its velocity track using an expired observation.
			if (!slot.fresh(hrt_absolute_time())) { continue; }

			const auto velocity = arm.configured() ? arm.velocity : matrix::Vector3d{r.east, r.north, r.up};
			track.step(sample, dt, _gain, slot.epoch, slot.state.last, r.xyz, slot.targetDelay(), velocity);

			if (track.epoch) {
				track.health.update(*_mid, track.delay, track.td.value, sample - track.started, dt);
			}
		}
	}

	void Run() override
	{
		if (should_exit()) {
#ifdef KTY_DUAL_IMU
			_secondary.unregisterCallback();
#endif
			_imu.unregisterCallback();
			saveBindings();
			ScheduleClear();
			exit_and_cleanup(desc);
			return;
		}

		ScheduleDelayed(50000);

		const bool parameters_changed = _mag_params.updated();

		if (_mag_status.updated() || _mag_control.updated() || parameters_changed) {
			vehicle_control_mode_s mode{};
			sensors_status_s status{};
			_mag_control.copy(&mode);
			_mag_status.copy(&status);
			observeMagGround(hrt_absolute_time(), mode.timestamp, mode.flag_armed, status.timestamp);
		}

		if (parameters_changed) {
			parameter_update_s change{};
			_mag_params.copy(&change);
			checkBindings(false, change.timestamp);
			routeMag(hrt_absolute_time());
		}

		reportHeading(hrt_absolute_time());

		if (coldStart()) {
			_boot_status_sub.update(&_boot_status);
			const int reason = _mag_reason.load();

			if (!_mag_warned && (reason == Startup::Strength || reason == Startup::NoField)) {
				_mag_warned = true;
				mavlink_log_warning(&_mag_log, "KTY mag: %s (%d/%d mG)", magReason(reason), _mag_raw.load(), _mag_filtered.load());
			}
		}

#if defined(CONFIG_ARCH_BOARD_PX4_SITL) || defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
		if (buffered()) {
#ifdef KTY_DUAL_IMU
			for (unsigned i = 0; i < kty_imu_s::ORB_QUEUE_LENGTH; ++i) {
				processImu();
				if (_pending || _reselect || !primary().updated()) { return; }
			}
			if (primary().updated()) { ScheduleNow(); }
#else
			for (unsigned i = 0; i < kty_imu_s::ORB_QUEUE_LENGTH && _imu.updated(); ++i) {
				processImu();

				if (_reselect) {
					return;
				}
			}

			if (_imu.updated()) {
				ScheduleNow();
			}
#endif

			return;
		}

#endif
		processImu();
	}

	using Loss = kty_attitude_loss_s;

	// Diagnostics only. Never read the clock or affect an acceptance decision.
	void rememberLoss(const vehicle_imu_s &imu, uint64_t accel, uint8_t reason, uint16_t conditions,
			  bool bad = false)
	{
		if (!_output || !_output->last_public) { return; }

		auto &d = _output->pending_loss;

		if (d.timestamp_sample == _output->last_public) { return; }

		d = {};
		d.timestamp_sample = _output->last_public;
		d.reason = reason;
		d.conditions = conditions;
		d.gyro_end = imu.timestamp_sample;
		d.accel_end = accel;
		d.accel_clipping = imu.delta_velocity_clipping;
		d.gyro_clipping = imu.delta_angle_clipping;
		const auto recent = [&imu](uint64_t t) {
			return t && imu.timestamp_sample > t && imu.timestamp_sample - t < 100000;
		};
		d.previous_bad = uint8_t(recent(_last_clip) + recent(_prior_clip));

		if (bad) {
			const bool contiguous = _clip_accel_end && _last_clip == _last.timestamp_sample
						&& imu.timestamp_sample > _last_clip && imu.timestamp_sample - _last_clip == imu.delta_angle_dt
						&& accel > imu.delta_velocity_dt && accel - imu.delta_velocity_dt == _clip_accel_end;
			d.consecutive_bad = contiguous ? uint8_t(1 + _diagnostic_run) : 1;
		}
	}

	void processImu()
	{
		stepImu();
		if (_restart || _reselect) { _mag_peak.clear(); }
		// Hard faults can be followed by indefinitely invalid or absent input.
		if (_restart && _output) { _output->withdrawAttitude(hrt_absolute_time()); }
	}

#ifdef KTY_DUAL_IMU
	uORB::SubscriptionCallbackWorkItem _secondary{this, ORB_ID(kty_imu), 1};
	uORB::Publication<sensor_selection_s> _selected{ORB_ID(sensor_selection)};
	kty::ImuHandover _standby;
	sensor_selection_s _requested{};
	bool _second{}, _pending{}, _faulted{}, _external_vote{};
	kty_imu_s _fault{};

	static bool matches(const sensor_selection_s &s, const vehicle_imu_s &m)
	{
		return s.timestamp && m.gyro_device_id && m.accel_device_id
		       && s.gyro_device_id == m.gyro_device_id && s.accel_device_id == m.accel_device_id;
	}

	static bool physicalPair(const vehicle_imu_s &m)
	{
		// H743-v2 has a split BMI088 and a combined BMI270. Instance
		// order alone cannot rule out a reversed startup order on one axis.
		device::Device::DeviceId g{}, a{};
		g.devid = m.gyro_device_id;
		a.devid = m.accel_device_id;
		return g.devid_s.bus_type == a.devid_s.bus_type && g.devid_s.bus == a.devid_s.bus
		       && ((g.devid_s.devtype == DRV_GYR_DEVTYPE_BMI088 && a.devid_s.devtype == DRV_ACC_DEVTYPE_BMI088)
			   || (g.devid_s.devtype == DRV_IMU_DEVTYPE_BMI270 && a.devid_s.devtype == DRV_IMU_DEVTYPE_BMI270));
	}

	uORB::SubscriptionCallbackWorkItem &primary() { return _second ? _secondary : _imu; }
	uORB::SubscriptionCallbackWorkItem &backup() { return _second ? _imu : _secondary; }

	bool readPair(kty_imu_s &packet, bool &switched, bool &lost)
	{
		using Pair = kty::ImuHandover;
		sensor_selection_s vote{};

		if (_selection.update(&vote) && vote.timestamp && vote.timestamp <= hrt_absolute_time()
		    && vote.gyro_device_id && vote.accel_device_id) {
			_requested = vote;
		}

		if (_reselect) {
			for (uint8_t i = 0; i < 2; ++i) {
				uORB::Subscription sub{ORB_ID(kty_imu), i};
				if (sub.copy(&packet) && matches(_requested, packet.imu) && physicalPair(packet.imu)) {
					_second = i != 0;
					_ids = _requested;
					_have_sequence = false;
					_reselect = false;
					_standby.clear();
					break;
				}
			}
			if (_reselect) { return false; }
		}

		for (unsigned i = 0; i < kty_imu_s::ORB_QUEUE_LENGTH && backup().update(&packet); ++i) {
			if (physicalPair(packet.imu)) {
				_standby.observe(packet, _last, _previous_acc_end, hrt_absolute_time());
			} else {
				_standby.clear();
			}
		}

		const auto generation = primary().get_last_generation();
		const bool read = !_pending && primary().update(&packet);
		const uint64_t now = hrt_absolute_time();
		const bool live = !_restart && _last.timestamp_sample && _previous_acc_end
				  && !_reject_tail && !_clip_tail && !_clip_accel_end;

		// Replays carry no new interval. Still evaluate the last real
		// sample's deadline and a pending vote on this callback.
		const bool received = read && !(live && _standby.replayed(packet, _last, _previous_acc_end));

		if (received && live) {
			lost = primary().get_last_generation() != generation + 1u
			       || (_have_sequence && packet.sequence != _sequence + 1u);
			const bool broken = !Pair::connected(packet, _last, _previous_acc_end);
			const bool bad = !matches(_ids, packet.imu) || !Pair::usable(packet, now) || broken;
			lost |= broken;
			// With a fixed phase offset the overlap may always be too
			// short. Hold at most one active interval while the requested
			// pair completes the overlap. Retain that interval on timeout.
			const bool voted = _standby.requested(_requested.gyro_device_id, _requested.accel_device_id);
			if ((bad || voted) && _standby.qualified(now)) {
				_pending = true;
				_faulted = bad;
				_fault = packet;
				_fault.data_gap |= broken;
			}
		}

		const bool silent = !received && !_pending && now > _last.timestamp_sample
				    && now - _last.timestamp_sample >= kty::Timing::pair_age_us;
		const bool request = !matches(_requested, _last);
		if (live && ((_pending && _faulted) || silent || request)) {
			kty_imu_s joined{};
			if (_standby.take(_last, _previous_acc_end, now, joined)
			    && ((_pending && _faulted) || silent || matches(_requested, joined.imu))) {
				packet = joined;
				_second = !_second;
				_standby.finishHandover();
				_pending = false;
				_have_sequence = false;
				_ids.timestamp = now;
				_ids.gyro_device_id = packet.imu.gyro_device_id;
				_ids.accel_device_id = packet.imu.accel_device_id;
				_requested = _ids;
				// With SENS_IMU_MODE=0 the estimator owns subsequent
				// selection notices. Do not compete with the native voter.
				if (!_external_vote) { _selected.publish(_ids); }
				switched = true;
				lost = false;
				_source_change.fetch_add(1);
				return true;
			}
		}

		if (_pending) {
			// A second source may be a fraction of a period behind. Never
			// consume a later primary packet across the rejected interval.
			if (live && (_faulted || request) && now - _last.timestamp_sample < kty::Timing::pair_age_us
			    && _standby.qualified(now)) {
				ScheduleDelayed(kty::Timing::pair_age_us - (now - _last.timestamp_sample));
				return false;
			}

			packet = _fault;
			_pending = false;
			_standby.clear();
			return true;
		}

		return received;
	}
#endif

	void stepImu()
	{
		bool switched = false;
		bool source_gap = false;
#ifndef KTY_DUAL_IMU
		sensor_selection_s selection{};

		if (_selection.update(&selection)) {
			if (selection.gyro_device_id != _ids.gyro_device_id || selection.accel_device_id != _ids.accel_device_id) {
				_source_change.fetch_add(1);
				_reselect = true;
			}

			_ids = selection;
		}

		const auto now = hrt_absolute_time();

		if (!_ids.timestamp || _ids.timestamp > now || !_ids.gyro_device_id || !_ids.accel_device_id) {
			_reselect = true;
			_restart = true;
			return;
		}

		// Never assume instance zero or combine sensors from different IMUs.
		if (_reselect) {
			_restart = true;

			uint8_t instances = ORB_MULTI_MAX_INSTANCES;
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
			if (buffered()) {
				instances = 1;
			}

#endif
			for (uint8_t i = 0; i < instances; ++i) {
#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
				uORB::Subscription sub{ORB_ID(kty_imu), i};
				kty_imu_s packet{};
				auto &candidate = packet.imu;
				const bool found = sub.copy(&packet);
#else
				uORB::Subscription sub{ORB_ID(vehicle_imu), i};
				vehicle_imu_s candidate{};
				const bool found = sub.copy(&candidate);
#endif

				if (found && candidate.gyro_device_id == _ids.gyro_device_id
				    && candidate.accel_device_id == _ids.accel_device_id && _imu.ChangeInstance(i)) {
					_reselect = false;
					_have_sequence = false;
					break;
				}
			}

			if (_reselect) {
				return;
			}
		}

#endif
		vehicle_imu_s imu{};
		uint64_t accel_stamp{};
#ifndef KTY_DUAL_IMU
		const auto generation = _imu.get_last_generation();
#endif

		bool sequence_gap = false;
#if defined(CONFIG_ARCH_BOARD_PX4_SITL) || defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
		if (buffered()) {
			kty_imu_s packet{};

#ifdef KTY_DUAL_IMU
			if (!readPair(packet, switched, source_gap)) { return; }
#else
			if (!_imu.update(&packet)) { return; }
#endif

			imu = packet.imu;
			accel_stamp = packet.accel_end;
#ifndef KTY_DUAL_IMU
			// readPair already checked dual IMUs against the original
			// packet. A joined integral is not a second raw packet identity.
			// The packet sequence and uORB generation describe transport.
			// Never bridge a missing physical interval. Conversely a duplicate
			// cannot revoke or refresh the last valid measurement.
			if (!_restart && !_clip_tail && !_clip_accel_end && !_reject_tail
			    && kty::ImuHandover::duplicate(packet, _last, _previous_acc_end)) { return; }
#endif

			sequence_gap = _have_sequence && packet.sequence != _sequence + 1u;
			_sequence = packet.sequence;
			_have_sequence = true;
			// A continuous publication sequence cannot rule out raw sensor loss.
			bool invalid_packet = packet.data_gap || !packet.accel_end || packet.accel_end > imu.timestamp
					      || packet.accel_end < imu.delta_velocity_dt;
#if defined(KTY_SIM_IMU)
			// Synthetic vectors share both endpoints. Physical clocks are independent.
			invalid_packet |= packet.accel_end != imu.timestamp_sample || imu.delta_velocity_dt != imu.delta_angle_dt;
#endif

			if (invalid_packet) {
				rememberLoss(imu, accel_stamp, Loss::PACKET, (packet.data_gap ? Loss::DATA_GAP : 0)
					     | (sequence_gap ? Loss::SEQUENCE_GAP : 0));
				_raw_gap.fetch_add(1);
				_restart = true;
				perf_count(_invalid);
				return;
			}

#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
			_accel_end = packet.accel_end;
#else
			_backlog = _imu.updated() || hrt_elapsed_time(&imu.timestamp_sample) > kty::Timing::pair_age_us;

			if (_backlog) {
				perf_count(_caught);
			}
#endif

		} else
#endif
		if (!_imu.update(&imu)) {
			return;
		}

		// The next integrator window shares the clipped endpoint even
		// when this sample causes a full epoch restart.
		const bool rejected_tail = _reject_tail;
		const matrix::Vector3f velocity{imu.delta_velocity};
		const bool bad_force = imu.delta_velocity_clipping || !velocity.isAllFinite();
		_reject_tail = imu.delta_angle_clipping || bad_force;
		_reselect = imu.gyro_device_id != _ids.gyro_device_id || imu.accel_device_id != _ids.accel_device_id;
		const matrix::Vector3f delta{imu.delta_angle};
		const auto received = hrt_absolute_time();
		constexpr uint32_t max_age_us = 100000; // Input diagnostics only.

		if (rejected_tail || _reselect || imu.timestamp_sample <= _last.timestamp_sample || imu.timestamp_sample > received
		    || received - imu.timestamp_sample > max_age_us || !imu.delta_angle_dt || imu.delta_angle_dt > max_age_us
		    || !imu.delta_velocity_dt || imu.delta_velocity_dt > max_age_us
		    || imu.delta_angle_clipping
		    || !delta.isAllFinite()) {
			rememberLoss(imu, accel_stamp, Loss::INPUT, (rejected_tail ? Loss::REJECTED_TAIL : 0)
				     | (_reselect ? Loss::RESELECT : 0), bad_force);
			_restart = true;
			perf_count(_invalid);
			return;
		}

		const double acc_dt = imu.delta_velocity_dt * 1.e-6;
		const double gyro_dt = imu.delta_angle_dt * 1.e-6;
		const matrix::Vector3d gyro = matrix::Vector3d{delta(0), delta(1), delta(2)} / gyro_dt;

#ifndef KTY_DUAL_IMU
		source_gap = _imu.get_last_generation() != generation + 1u;
#endif
		const bool notified_gap = sequence_gap || source_gap;
		bool queue_gap = notified_gap;
#if defined(CONFIG_ARCH_BOARD_PX4_SITL) || defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
		if (notified_gap && buffered() && !_restart && !_clip_tail && !_clip_accel_end
		    && !bad_force && imu.timestamp_sample - _last.timestamp_sample == imu.delta_angle_dt
		    && accel_stamp > _previous_acc_end && accel_stamp - _previous_acc_end == imu.delta_velocity_dt
		    && kty::ImuHandover::same(imu, _last)) {
			queue_gap = false;
			_queue_gap.fetch_add(1);
		}
#endif
		const bool calibration = !switched && (imu.gyro_calibration_count != _last.gyro_calibration_count
						      || imu.accel_calibration_count != _last.accel_calibration_count);

		if (switched) {
			_mag_peak.clear();
			// The online gyro residual belongs to the prior physical unit.
			// Keep the attitude, navigation filters and flight epoch.
			_bias.zero();
		}
		const bool time_gap = _last.timestamp_sample && imu.timestamp_sample - _last.timestamp_sample > 2ULL * imu.delta_angle_dt;

		// Up to two adjacent bad force windows may share one quarantine.
		// This is not an attitude fallback: publish nothing for either window.
		// Do not count a recovered finite clip as part of a new gap. A separated
		// event requires two finite clips. A clip on the first recovery
		// window shares the original gap only with contiguous endpoints.
		const bool quarantine = _clip_tail;
		_clip_tail = false;
		if (_restart) { _clip_accel_end = 0; _joined_clip = false; }
		const bool recovering = !quarantine && _clip_accel_end != 0;
		constexpr unsigned axes = vehicle_imu_s::CLIPPING_X | vehicle_imu_s::CLIPPING_Y | vehicle_imu_s::CLIPPING_Z;
		// Limit the entire joined gap, including the second tail and first clean endpoint.
		const bool expired = _joined_clip && (!_output || !_output->clip_gyro_start || !_output->clip_accel_start
				     || imu.timestamp_sample - _output->clip_gyro_start > kty::Timing::progress_limit_us
				     || accel_stamp - _output->clip_accel_start > kty::Timing::progress_limit_us);
		if (_clip_accel_end && (expired || queue_gap || calibration || time_gap
					|| imu.timestamp_sample - _last.timestamp_sample != imu.delta_angle_dt
					|| accel_stamp <= imu.delta_velocity_dt || accel_stamp - imu.delta_velocity_dt != _clip_accel_end)) {
			rememberLoss(imu, accel_stamp, Loss::CONTINUITY,
				     (expired ? Loss::EXPIRED : 0) | (queue_gap ? Loss::QUEUE_GAP : 0)
				     | (calibration ? Loss::CALIBRATION : 0) | (time_gap ? Loss::TIME_GAP : 0)
				     | (imu.timestamp_sample - _last.timestamp_sample != imu.delta_angle_dt ? Loss::GYRO_BREAK : 0)
				     | (accel_stamp <= imu.delta_velocity_dt || accel_stamp - imu.delta_velocity_dt != _clip_accel_end
					? Loss::ACCEL_BREAK : 0), bad_force);
			_clip_accel_end = 0;
			_restart = true;
			perf_count(_invalid);
			return;
		}

		if (bad_force) {
			// The first window alone starts at the last published clean endpoint.
			// The dual-clock check above already checked adjacency to its tail.
			const bool second = quarantine && _clip_accel_end && _last_clip == _last.timestamp_sample
					    && _output && _output->clip_gyro_start && _output->clip_gyro_start < _last_clip
					    && _last_clip - _output->clip_gyro_start == _last.delta_angle_dt
					    && _output->clip_accel_start == _previous_acc_end;
			const bool finite_clip = imu.delta_velocity_clipping && velocity.isAllFinite();
			const bool repeated = _last_clip && imu.timestamp_sample - _last_clip < 100000;
			// Do not retire a recovered, published attitude because of
			// the count of earlier isolated accelerometer events. Never
			// extend an unfinished quarantine or admit a nonfinite value.
			const bool recovered = finite_clip && _last_finite_clip && !quarantine && !recovering
					       && _output && _output->last_public == _last.timestamp_sample
					       && _output->published_epoch == _epoch && _last.timestamp_sample > _last_clip;
			const bool exhausted = !recovered && _prior_clip && imu.timestamp_sample - _prior_clip < 100000;

			// Clip, shared endpoint, clip: neither the contaminated tail
			// nor the second clip is an observation. The dual-clock check
			// above has already verified their exact adjacency.
			const bool joined = recovering && finite_clip && _last_finite_clip && _last_clip && _output
					    && _output->clip_gyro_start && _output->clip_accel_start == _previous_acc_end
					    && _output->clip_gyro_start < _last_clip && _last_clip < _last.timestamp_sample
					    && _last.timestamp_sample - _last_clip == _last.delta_angle_dt
					    && imu.timestamp_sample - _output->clip_gyro_start < kty::Timing::progress_limit_us
					    && accel_stamp - _previous_acc_end < kty::Timing::progress_limit_us
					    && imu.timestamp_sample - _output->clip_gyro_start <= 12000
					    && accel_stamp > _previous_acc_end && accel_stamp - _previous_acc_end <= 12000;

			if (!_output || !buffered() || (imu.delta_velocity_clipping & ~axes)
			    || !accel_stamp || accel_stamp <= imu.delta_velocity_dt
			    || !_previous_acc_end || (!second && !joined && accel_stamp - imu.delta_velocity_dt != _previous_acc_end)
			    || _restart || queue_gap || calibration || time_gap || _initialization != tilt_aligned
			    || imu.timestamp_sample - _last.timestamp_sample != imu.delta_angle_dt
			    || exhausted || (repeated && !second && (!finite_clip || !_last_finite_clip))) {
				rememberLoss(imu, accel_stamp, Loss::BAD_FORCE,
					     (exhausted ? Loss::EXHAUSTED : 0) | (joined ? Loss::JOINED : 0)
					     | (queue_gap ? Loss::QUEUE_GAP : 0) | (calibration ? Loss::CALIBRATION : 0)
					     | (time_gap ? Loss::TIME_GAP : 0)
					     | (imu.timestamp_sample - _last.timestamp_sample != imu.delta_angle_dt ? Loss::GYRO_BREAK : 0)
					     | (!second && !joined && accel_stamp - imu.delta_velocity_dt != _previous_acc_end
						? Loss::ACCEL_BREAK : 0), true);
				_restart = true;
				perf_count(_invalid);
				return;
			}
			_impact = {};
			if (finite_clip && imu.delta_velocity_clipping == vehicle_imu_s::CLIPPING_Z && !second && !joined
			    && _output->l.v_z_valid) {
				_impact.start(accel_stamp, impactArm(imu.timestamp_sample), impactFix(), _prediction.velocity(2));
			}

			_reject_tail = false;
			_clip_tail = true;
			_joined_clip = joined;
			_diagnostic_run = second ? 2 : 1;
			_prior_clip = _last_clip;
			_last_clip = imu.timestamp_sample;
			_last_finite_clip = finite_clip;
			if (!second && !joined) {
				_output->clip_gyro_start = _last.timestamp_sample;
				_output->clip_accel_start = accel_stamp - imu.delta_velocity_dt;
			}
		}

		if (_restart || queue_gap || calibration || time_gap) {
			rememberLoss(imu, accel_stamp, Loss::EPOCH, (queue_gap ? Loss::QUEUE_GAP : 0)
				     | (calibration ? Loss::CALIBRATION : 0) | (time_gap ? Loss::TIME_GAP : 0));
			_clip_tail = false;
			_joined_clip = false;
			_previous_acc_end = _clip_accel_end = 0;
			if (_output) { _output->clip_gyro_start = _output->clip_accel_start = 0; }
			_queue_gap.fetch_add(queue_gap);
			_cal_change.fetch_add(calibration && _last.timestamp_sample);
			_time_gap.fetch_add(time_gap);
			_other.fetch_add(_restart && !queue_gap && !calibration && !time_gap);
			if (_output) { _output->withdrawAttitude(hrt_absolute_time()); }
			_slot.store(-1);
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
			// Report at most once per aligned epoch, before clearing the old sample.
			if (_initialization == tilt_aligned) {
				PX4_WARN("IMU epoch %llu:%llu g%u:%u d%u a%u p%d c%d%d",
					 (unsigned long long)_last.timestamp_sample, (unsigned long long)imu.timestamp_sample,
					 generation, _imu.get_last_generation(), (unsigned)imu.delta_angle_dt,
					 (unsigned)(received - imu.timestamp_sample), (int)_restart,
					 (int)(_last.gyro_calibration_count != imu.gyro_calibration_count),
					 (int)(_last.accel_calibration_count != imu.accel_calibration_count));
			}

#endif
			perf_count(_epochs);
			if (!coldStart()) {
				_mag_start = {};

			} else if (_mag_start.first) {
				_mag_start.wait(Startup::Changed);
			}

			// Do not change north during an in-flight estimator restart.
			const double prior_declination = _frames.declination_deg;
			const double prior_motion = _frames.motion_enu;
			_motion.interrupt();
			_frames = {};
			_frames.motion_enu = prior_motion;
			_frames.declination_deg = prior_declination;
			_frames.absolute = kty::HeadingFrames::up(prior_motion - prior_declination * (M_PI / 180.));
			_site_checked = false;
			_declination = _dip = _strength = NAN;

			if (_history) {
				_history->reset();
				_prior_alignment = {};
				_qualified_alignment = 0;

				if (_mid) {
					_mid->reset();
				}

				for (auto &track : _position_tracks) {
					track = {};
				}

				for (auto &arm : _arms) {
					arm.clear();
				}

				for (auto &slot : _positions) {
					slot.resetTracking();
				}
			}

			_q = matrix::Quatf{};
			_acc = {};
			_gyro = {};
			_acc_change = {};
			_fields.reset();
			_mag_peak.clear();
			_initialization = 0;
			_health = {};
			_position_selection = {};
			_selected_latched = false;
			_bias.zero();
			_aided_updates = 0;
			resetPrediction();
			_impact = {};
			_epoch = imu.timestamp_sample;
			_steps = 0;
			_alignment = matrix::Quatd{};
		}

		// Only KTY propagation uses the preceding bias. Gyro TD4 still tracks raw rates.
		const matrix::Vector3d corrected = (gyro - _bias) * gyro_dt;
		_q += _q.derivative1(matrix::Vector3f{static_cast<float>(corrected(0)), static_cast<float>(corrected(1)),
						    static_cast<float>(corrected(2))});
		const float norm = _q.norm();
		_restart = !PX4_ISFINITE(norm) || norm <= 0.f;

		if (!_restart) {
			_q /= norm;

			if (_history) {
				_history->push(imu.timestamp_sample, _q);
				_last_gyro_dt_us = imu.delta_angle_dt;

				if (_mid) {
					if (bad_force || quarantine || recovering || _qualified_alignment != _last.timestamp_sample) {
						_prior_alignment = {};
					}
					updatePvt();
					_prior_alignment = {};
					if (_arms[0].configured() && _initialization == tilt_aligned && _frames.magnetic_seeded
					    && kty::PvtLever::PriorAlignment::canStore(_qualified_alignment, _last.timestamp_sample, _epoch,
									       bad_force || quarantine || recovering || _restart)) {
						_prior_alignment = {_last.timestamp_sample, _frames.attitude(_alignment)};
					}
				}
			}
		}

		// At this stage the acceleration frame is gyro-relative, not earth-aligned.
		const matrix::Quatd relative{_q(0), _q(1), _q(2), _q(3)};

		if (!_restart) {
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
			if (_backlog) {
				// Advance cached magnetic tracking without applying a newer report to history.
				_fields.update(relative, imu.timestamp_sample, gyro_dt, _mag_gain, _history);

			} else
#endif
			{
				// The field rotates with the gyro attitude, not the asynchronous accel window.
				updateMag(relative, received, gyro_dt);
			}
		}

#if defined(KTY_SITL_RECEIPTS)
		if (buffered() && !_restart) {
			recordInputs(imu.timestamp_sample);
		}

#endif
		// Trapezoid integration shares one boundary sample with the next window.
		if (bad_force || quarantine) {
			_mag_peak.clear();
			_motion.interrupt();
			if (quarantine && !bad_force && _impact.cut) { _impact.cut = accel_stamp; }
			_clip_accel_end = accel_stamp;
			// Keep the rate tracker on the same validated gyro as the quaternion.
			_restart = _restart || !_gyro.update(gyro, gyro_dt, _gain);
			if (_restart) { rememberLoss(imu, accel_stamp, Loss::PROPAGATION, 0); }
			_last = imu;
			perf_count(_invalid);
			return;
		}

		const matrix::Vector3d acceleration = matrix::Vector3d{velocity} / acc_dt;
		const matrix::Vector3d rotated = relative.rotateVector(acceleration);

		if (_initialization == 0) {
			_acc.value = rotated;
		}

		const float acc_gain = _initialization < fast_samples ? 30.f * _gain : _gain;
		_restart = _restart || !_gyro.update(gyro, gyro_dt, _gain) || !_acc.update(rotated, acc_dt, acc_gain);

		if (!_restart && _initialization < fast_samples) {
			++_initialization;

		} else if (!_restart) {
			perf_count(_tracking);

			if (_initialization == fast_samples) {
				seedTilt(imu.timestamp_sample);

				if (_initialization == tilt_aligned) {
					// MAX re-enters the nominal TD4 block on the alignment sample.
					_restart = !_acc.update(rotated, acc_dt, _gain);
				}
			}

			if (!_restart && _initialization == tilt_aligned) {
				// AccVel tracks the derivative of specific force, not vehicle velocity.
				// Acceleration history advances even when public output is skipped.
				const double span = _previous_acc_end && accel_stamp > _previous_acc_end
						    ? (accel_stamp - _previous_acc_end) * 1.e-6 : acc_dt;
				_restart = !_acc_change.update((rotated - _previous_acc) / span, acc_dt, _gain);

				if (!_restart) {
					if (_mid) {
						trackPositions(imu.timestamp_sample, acc_dt);
					}

					updateTilt(imu, acc_dt, acceleration);
				}
			}
		}

		if (recovering) {
			// A late or unpublished first recovery must not authorize any later gap.
			_clip_accel_end = 0;
			_joined_clip = false;
			if (_output) { _output->clip_gyro_start = _output->clip_accel_start = 0; }
		}

		_previous_acc_end = accel_stamp;
		_previous_acc = rotated;
		_last = imu;
		if (_restart) { rememberLoss(imu, accel_stamp, Loss::PROPAGATION, 0); }
		perf_count(_restart ? _invalid : _accepted);
	}

	// PX4 supplies calibrated, rotated FRD reports. Bind roles by ID, not instance order.
	void updateMag(const matrix::Quatd &relative, uint64_t now, double dt)
	{
		for (int i = 0; i < _mag_count; ++i) {
			if (!_mag_sub[i].update(&_fields.reports[i])) {
				continue;
			}

#if defined(KTY_SITL_RECEIPTS)
			if (buffered() && i == 0) {
				const auto &mag = _fields.reports[i];
				_receipt.mag_timestamp = mag.timestamp;
				_receipt.mag_sample = mag.timestamp_sample;
				_receipt.mag_device_id = mag.device_id;
				_receipt.mag_calibration_count = mag.calibration_count;
				memcpy(_receipt.magnetometer_ga, mag.magnetometer_ga, sizeof(_receipt.magnetometer_ga));
			}

#endif
		}

		routeMag(now);
		_fields.update(relative, now, dt, _mag_gain, _history);
	}

	// In FRD a stationary accelerometer points up. This is only a tilt
	// candidate: magnitude alone cannot rule out translation or resolve yaw.
	void seedTilt([[maybe_unused]] uint64_t sample)
	{
		const double ratio = _acc.value.norm() / static_cast<double>(CONSTANTS_ONE_G);

		if (!(ratio > 0.9 && ratio < 1.1)) {
			return;
		}

		const matrix::Vector3f up{static_cast<float>(_acc.value(0)), static_cast<float>(_acc.value(1)),
					  static_cast<float>(_acc.value(2))};
		const matrix::Quatf correction{up, matrix::Vector3f{0.f, 0.f, -1.f}};
		const matrix::Quatf candidate = correction * _q;

		if (!candidate.isAllFinite()) {
			return;
		}

		_alignment = matrix::Quatd{correction(0), correction(1), correction(2), correction(3)};
		_initialization = tilt_aligned;
		_acc.rate.zero();
		_acc.second.zero();
		_acc.third.zero();
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
		PX4_INFO("tilt seed %llu %.7f %.7f %.7f %.7f", (unsigned long long)sample,
			 (double)candidate(0), (double)candidate(1), (double)candidate(2), (double)candidate(3));
#endif
	}

	// MAX pure-acceleration candidate score. Not a probability or a bias estimate.
	struct AccHealth {
		matrix::Vector3d last{}, low{}, high{};
		double span{}, length_min{-10.}, length_max{10.};
		bool initialized{};
		bool latched{};
		matrix::Vector3d change_min{}, change_max{};
		double width_min{-50.}, width_max{50.};

		static void envelope(double alpha, double value, double &lo, double &hi)
		{
			lo = value < lo ? value : lo + alpha * (value - lo);
			hi = value > hi ? value : hi + alpha * (value - hi);
		}

		void motion(const matrix::Vector3d &body_change, double dt)
		{
			const double alpha = 0.5 * dt;

			for (int i = 0; i < 3; ++i) {
				envelope(alpha, body_change(i) * 100., change_min(i), change_max(i));
			}

			envelope(alpha, (change_max - change_min).norm(), width_min, width_max);
		}

		// One latch per correction path; source switches do not reset the selected latch.
		static double gate(double score, uint64_t elapsed_us, bool &locked)
		{
			if (score > 0.) {
				locked = locked || elapsed_us > 5000000ULL;
				return score;
			}

			return locked ? 0. : 0.5;
		}

		double weight(double score, uint64_t elapsed_us)
		{
			return gate(score, elapsed_us, latched);
		}

		double update(const matrix::Vector3d &error, double length_cm_s2, double dt, double frequency)
		{
			if (!(length_cm_s2 > 0.7 * 980.665)) {
				return -1000.;
			}

			const double alpha = 0.8 * dt;
			if (!initialized) {
				last = error;
				initialized = true;
			}

			const auto rate = (error - last) * frequency;
			last = error;

			for (int i = 0; i < 3; ++i) {
				envelope(alpha, rate(i), low(i), high(i));
			}

			const double width = (high - low).norm();
			const double change = frequency * (width - span);
			span = width;
			envelope(alpha, length_cm_s2 - 980.665, length_min, length_max);
			const double a = change * (180. / M_PI) * 5.;
			const double b = width * (180. / M_PI) * 5.;
			const double c = length_max - length_min;
			return 1. - (a * a + b * b + c * c);
		}
	};

	AccHealth _health{};

	uORB::Subscription _air_data{ORB_ID(vehicle_air_data)};
	vehicle_air_data_s _air{};
	uint64_t _baro_start{};
	double _baro_zero{}, _interval{};
	kty::NavigationCycle _cycle{};
	kty::GlobalPvtGate _gate[3]{};
	kty::GlobalErrorObserver _peer[3]{};
	kty::GlobalSelection::Slot _slot_data[3]{};

	void resetBaro()
	{
		if (_z_log.steps) { ++_z_log.baro_resets; }
		_air = {};
		_baro_start = 0;
		_interval = 0.;
		_gate[2] = {};
		_peer[2] = {};
		// This is only slot 4. The shared datum belongs to the active
		// vertical bank, not to the lifetime of a single pressure sensor.
	}

	uint64_t updateBaro()
	{
		vehicle_air_data_s a{};
		// Do not assign a current barometer report to a historical SITL IMU bin.
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
		const bool updated = !_backlog && _air_data.update(&a);
#else
		const bool updated = _air_data.update(&a);
#endif
		// A report published during the copy must not look future-dated.
		// Use one post-copy time for expiry and this navigation cycle.
		const auto now = hrt_absolute_time();

		const bool expired = _air.timestamp_sample && (now < _air.timestamp_sample || now - _air.timestamp_sample > 250000);
		const bool valid = updated && a.baro_device_id && a.timestamp_sample >= _epoch
				   && a.timestamp_sample > _air.timestamp_sample && a.timestamp_sample <= a.timestamp
				   && a.timestamp <= now && now - a.timestamp_sample <= 250000
				   && a.baro_pressure_pa > 0.f && PX4_ISFINITE(a.baro_pressure_pa)
				   && PX4_ISFINITE(a.baro_alt_meter);

		if (!valid) {
			// No new correction. Do not advance the accepted sample clock.
			if (expired) { resetBaro(); }

			return now;
		}

		if (_air.timestamp_sample && (a.baro_device_id != _air.baro_device_id
		    || a.calibration_count != _air.calibration_count
		    || a.timestamp_sample - _air.timestamp_sample > 250000)) {
			resetBaro();

		} else if (_air.timestamp_sample && fabsf(a.baro_alt_meter - _air.baro_alt_meter) > 2.f) {
			// A suspect observation is not a new datum or a loss of every
			// vertical source. Keep only the bounded, original sample.
			if (expired) { resetBaro(); }

			return now;
		}

		if (!_baro_start) {
			_baro_start = a.timestamp_sample;
			_baro_zero = double(a.baro_alt_meter) - (_cycle.vertical.acquired ? _prediction.position(2) * .01 : 0.);
		} else {
			_interval = (a.timestamp_sample - _air.timestamp_sample) * 1.e-6;
		}

		_air = a;
		return now;
	}

	// Account all integration windows, even when the logger samples at 10 Hz.
	// Never feed these counters back into the state or selection.
	uORB::Publication<kty_vertical_status_s> _z_report{ORB_ID(kty_vertical_status)};
	kty_vertical_status_s _z_log{};
	double _sum_gyro{}, _sum_accel{}, _dz_pred{}, _dv_pred{}, _dz_update{}, _dv_update{};

	// The same MAX bank owns prediction, delayed observations, Z then XY
	// feedback and the single decimated history write. No GPS requirement for Z.
	kty::ImpactRecovery _impact{};
	bool _impact_quality{};

	uint64_t impactArm(uint64_t sample)
	{
		actuator_armed_s a{};
		return _north_arm.copy(&a) && a.timestamp && a.timestamp <= sample && sample - a.timestamp <= 1250000
		       && a.armed && !a.kill && !a.termination && !a.force_motor_stop && !a.in_esc_calibration_mode
		       ? a.armed_time : 0;
	}

	kty::ImpactRecovery::Fix impactFix() const
	{
		const auto &p = _positions[0];
		// Receipt-only receivers cannot date a fix relative to a short quarantine.
		if (!_impact_quality || !p.local_sample || p.local_sample > p.receipt || p.receipt != p.state.last
		    || !p.result.xyz || _arms[0].configured() || !usablePvt(0)) {
			return {};
		}

		return {p.local_sample, p.epoch, p.device, p.result.up};
	}

	bool navigate(uint64_t sample, double dt, double force_dt, const matrix::Quatd &attitude, const matrix::Vector3d &force)
	{
		auto &nav = *_errors;
		const auto now = updateBaro();
		const double start_z = _prediction.position(2);
		const double start_v = _prediction.velocity(2);
		if (!_cycle.predictPx4(nav, _prediction, attitude, force, dt, force_dt)) {
			// A failed rotation can return before NavigationOutput::update.
			// Distinguish loss of attitude from a prediction-only fault.
			if (!kty::NavigationOutput::validAttitude(attitude)) {
				_output->interruptAttitude();
			}

			return false;
		}

		const double pred_z = _prediction.position(2);
		const double pred_v = _prediction.velocity(2);
		const double hz = 1. / dt;
		kty::GlobalPvtGate::Packet p{};
		p.readable = p.available = _baro_start && _interval > 0.;
		p.stamp = _air.timestamp_sample;
		p.interval = _interval;
		p.delay = .02;
		p.z_trust = 300.;
		p.z_lt_trust = 50.;
		p.position(2) = (double(_air.baro_alt_meter) - _baro_zero) * 100.;
		_gate[2].updateZ(now, p, kty::GlobalPvtGate::Source::Relative);
		_cycle.observe(4, _gate[2], _peer[2], _slot_data[2], _baro_start, nav, hz, now);

		const bool baro = _gate[2].outer && _peer[2].stability.axis[2].present;
		const bool acquired = _cycle.vertical.acquired;

		for (unsigned i = 0; i < 2; ++i) {
			auto &gate = _gate[i];
			const auto session = gate.updateReceiver(_positions[i], _arms[i], _peer[i], now);
			const bool usable = session && usablePvt(i);
			// XYZ and baro are independent wide sources. Pair a new
			// receiver datum to local Up, never to the barometer slot.
			gate.relativeZ(usable, _prediction.position(2));
			_cycle.observe(6 + i, gate, _peer[i], _slot_data[i], usable ? session : 0, nav, hz, now);
		}

		const auto result = _cycle.stepPx4(nav, _prediction, now, hz, 0., *_history,
						  1.e6 / _last_gyro_dt_us, _frames, _alignment);
		// MS_Position +0x50f8: a wide Z source need not keep the offset
		// stability latch set. Publish only its current, selected correction.
		const auto &vertical = _cycle.vertical;
		const int source = vertical.primary;
		const bool qualified = (source == 4 && baro) || ((source == 6 || source == 7) && _gate[source - 6].z
				       && _peer[source - 6].stability.axis[2].present);
		nav.z.index = result.z.correct && vertical.acquired && qualified ? source : -1;

		if (acquired && !vertical.acquired) {
			// Last eligible Z source lost. Do not carry a provisional
			// replacement barometer offset or bias into cold acquisition.
			_cycle.vertical = {};
			nav.accumulated(2) = 0.;
			nav.vertical_origin = false;
			_baro_zero = _air.baro_alt_meter;
		}

		auto &z = _z_log;
		if (!z.steps) {
			z.epoch = sample;
			_sum_gyro = _sum_accel = _dz_pred = _dv_pred = _dz_update = _dv_update = 0.;
		}

		_sum_gyro += dt;
		_sum_accel += force_dt;
		_dz_pred += pred_z - start_z;
		_dv_pred += pred_v - start_v;
		_dz_update += _prediction.position(2) - pred_z;
		_dv_update += _prediction.velocity(2) - pred_v;
		if (z.steps && z.primary != source) { ++z.source_changes; }
		z.primary = static_cast<int8_t>(source);
		if (result.z.captured) { ++z.captures; }
		z.source = static_cast<int8_t>(nav.z.index);
		++z.steps;
		if (result.z.correct) { ++z.corrections; }

		// Count even a single rejected tick, without providing feedback to the selector.
		if (!_gate[0].outer) { ++z.pvt_unavailable; }
		if (!result.xy.correct) { ++z.xy_uncorrected; }

		if (now - z.timestamp >= 100000) {
			z.xy_primary = static_cast<int8_t>(_cycle.horizontal.selected);
			z.pvt_history = _peer[0].channel.history_time;
			z.baro_history = _peer[2].channel.history_time;
			z.pvt_position_z = float(_peer[0].channel.position.value(2) * .01);
			z.pvt_velocity_z = float(_peer[0].channel.velocity.value(2) * .01);
			z.timestamp = now;
			z.timestamp_sample = sample;
			z.baro_sample = _air.timestamp_sample;
			z.pvt_receipt = _positions[0].receipt;
			z.dt_gyro_s = float(_sum_gyro);
			z.dt_accel_s = float(_sum_accel);
			z.position_m = float(_prediction.position(2) * .01);
			z.velocity_m_s = float(_prediction.velocity(2) * .01);
			z.predicted_m = float(_dz_pred * .01);
			z.predicted_m_s = float(_dv_pred * .01);
			z.feedback_m = float(_dz_update * .01);
			z.feedback_m_s = float(_dv_update * .01);
			z.captured = result.z.captured;
			z.corrected = result.z.correct;
			for (int j = 0; j < 3; ++j) { z.bias_flu_m_s2[j] = float(vertical.feedback.body_bias(j) * .01); }
			_z_report.publish(z);
		}

		_output->relative_height = true;
		const int selected = _cycle.horizontal.selected - 6;
		nav.xy.index = -1;

		if (result.xy.correct && selected >= 0 && selected < 2 && usablePvt(selected)) {
			const auto &slot = _positions[selected];
			const auto &arm = _arms[selected];
			nav.xy.index = selected;
			nav.origin = slot.local;
			_output->gps = &slot;
			_output->gps_epoch = slot.epoch;
			_output->gps_eph = _accuracy[selected][0];
			_output->gps_speed_accuracy = _accuracy[selected][1];
			_output->gps_offset = arm.configured() ? arm.offset : matrix::Vector3d{};
			_output->gps_velocity = arm.configured() ?
				matrix::Vector3d{slot.result.east, slot.result.north, slot.result.up} - arm.velocity : matrix::Vector3d{};

			if (nav.z.index >= 0 && slot.result.xyz && !nav.vertical_origin) {
				nav.altitude = slot.result.alt - _output->gps_offset(2) - _prediction.position(2);
				nav.vertical_origin = true;
			}
		}

		if (_impact.cut) {
			const auto cut = _impact.cut;
			if (nav.xy.index != 0 || nav.z.index < 0 || !_output->l.v_z_valid || _output->navigation_interrupted
			    || _output->attitude_interrupted || sample > now || now - sample > kty::Timing::pair_age_us) {
				_impact = {};
			} else if (_impact.observe(sample, impactArm(sample), impactFix(), _prediction.velocity(2))) {
				_output->impact_sample = sample;
				_output->impact_cut = cut;
			}
		}

		if (nav.xy.index < 0 || nav.z.index < 0 || !_positions[nav.xy.index].result.xyz) {
			nav.vertical_origin = false;
		}

		return _prediction.position.isAllFinite() && _prediction.velocity.isAllFinite()
		       && _cycle.vertical.feedback.body_bias.isAllFinite();
	}

	float _accuracy[2][2]{};

	void resetPrediction()
	{
		_z_log = {};
		if (_output) {
			_output->navigation_interrupted = true;
		}

		_prediction = {};

		if (_errors) {
			_errors->reset();
			resetBaro();
			_cycle.vertical = {};
			_cycle.horizontal = {};
			for (int i = 0; i < 2; ++i) {
				_gate[i] = {};
				_peer[i] = {};
			}
		}
	}

	bool usablePvt(int i) const
	{
		const auto &slot = _positions[i];
		const auto &arm = _arms[i];
		if (!slot.fresh(hrt_absolute_time())) {
			return false;
		}
		return slot.result.available && slot.state.last && (!arm.configured() || (arm.ready && arm.stamp == slot.state.last));
	}

	int predictionGroup() const
	{
		if (!_frames.magnetic_seeded && !_frames.dao_connected) {
			return 0;
		}

		int group{};

		for (int i = 0; i < 2; ++i) {
			if (usablePvt(i)) {
				group |= _positions[i].result.xyz ? 3 : 2;
			}
		}

		return group;
	}

	// Non-publishing diagnostic (-f) only. Never a backup for navigate().
	void observePrediction(uint64_t sample, double dt, int group)
	{
		if (!group && _errors->active) {
			_errors->reset();
		}

		if (group != _errors->active) {
			_errors->vertical_origin = false;
			_errors->vertical_start = group == 3 ? sample : 0;
			_errors->active = group;
		}

		if (!group) {
			return;
		}

		for (int i = 0; i < 2; ++i) {
			const auto &track = _position_tracks[i];
			const auto &slot = _positions[i];
			const auto &arm = _arms[i];
			auto &channel = _errors->channels[i];

			if (!usablePvt(i)) {
				channel = {};
				continue;
			}

			const auto measurement = _errors->project(slot.result, arm.configured() ? arm.offset : matrix::Vector3d{});
			const double delay = track.epoch == slot.epoch ? track.delay : slot.targetDelay();
			const auto *past = _errors->lookup(delay, 1. / dt);
			const bool xyz = slot.result.xyz && past && past->time_us >= _errors->vertical_start;
			channel.observe(slot.epoch, xyz ? 3 : 2, past, measurement, dt, _errors->gains);
			channel.delay = delay;
			channel.xy_trust = slot.result.xy;
			channel.z_trust = slot.result.z;
		}

		if (!_errors->correct(_prediction, dt)) {
			resetPrediction();
			return;
		}

		_errors->store(sample, _prediction);
	}

	// Direct branch: transform the weighted P increment with the pre-update attitude.
	void updateTilt(const vehicle_imu_s &imu, double dt, const matrix::Vector3d &specific_frd)
	{
		const uint64_t sample = imu.timestamp_sample;
		const double length = _acc.value.norm();
		const double ratio = length / static_cast<double>(CONSTANTS_ONE_G);

		if (!(length > 0.)) {
			_mag_peak.clear();
			resetPrediction();
			return;
		}

		const matrix::Vector3d up = _alignment.rotateVector(_acc.value);
		// Preserve double precision across the angle and its time differences.
		// PX4's two-vector Quaternion constructor uses a float dot product.
		const matrix::Vector3d target{0., 0., -1.};
		const auto axis = up % target;
		const double sine = axis.norm();
		const double cosine = up.dot(target);
		matrix::Vector3d error{};

		if (sine * 100. >= DBL_EPSILON) {
			error = axis * (atan2(sine, cosine) / sine);

		} else if (cosine < 0.) {
			error(0) = -M_PI;
		}

		// PX4 supplies integrated samples, not the MAX configured acquisition clock.
		// MAX scores Acc_Mid, not the aligned residual used for the P/I step.
		const double score = _health.update(kty::pureHealthError(_acc.value), length * 100., dt, 1. / dt);

		if (!PX4_ISFINITE(score)) {
			_restart = true;
			return;
		}

		const matrix::Quatd integral{_q(0), _q(1), _q(2), _q(3)};
		double selected_weight{};
		kty::AidedTilt aided{};
		bool covered{};
		// The near-1g window qualifies a seed, not an already aligned
		// gyro integral. MS_Attitude scores acceleration independently;
		// a poor score does not stop heading or inertial propagation.
		const bool seed_force = ratio > 0.9 && ratio < 1.1;

		const bool first_scan = _output && _output->vehicle_enabled
					&& (!_frames.initial_scan_done || _output->published_epoch != _epoch);
		if (first_scan && !readyForScan(integral, seed_force)) {
			_mag_peak.clear();
			return;
		}

		// MAX calls MS_AttitudeHeading before selecting the position correction.
		// Consume this tick's heading, but project heading inputs with the prior tilt.
		updateNorth(imu.delta_angle_dt * 1.e-6);
		refineNorth(sample, dt, (_frames.correction * _alignment * integral).rotateVector(specific_frd));
		trackHeading(sample, imu.delta_angle_dt * 1.e-6, imu.delta_angle_dt, imu.delta_velocity_dt);
		_slot.store(_frames.selection.selected);

		if (coldStart()) {
			_mag_initial.store(_frames.initial);
			_mag_health.store(static_cast<int>(_frames.health));
		}

		if (_mid) {
			kty::PositionSelection::Round round(_position_selection.selected.id, score);

			for (int i = 0; i < 2; ++i) {
				const auto &track = _position_tracks[i];

				if (track.epoch && track.health.mature && track.health.covered && usablePvt(i)
				    && track.epoch == _positions[i].epoch && track.stamp == _positions[i].state.last) {
					round.offer(first_gps_slot + i, track.group, track.health.score);
				}
			}

			_position_selection.update(round);
			selected_weight = AccHealth::gate(_position_selection.selected.score, sample - _epoch, _selected_latched);
			const int index = _position_selection.selected.id - first_gps_slot;

			if (index >= 0 && index < 2 && selected_weight > 0.) {
				const auto &track = _position_tracks[index];
				const auto mid = _mid->read(track.delay, covered);

				if (covered) {
					aided.compute(_frames.correction * _alignment, _frames.absolute, integral,
						      mid, track.td.value, _gyro.value, _limit, _gyro_limit, _p, _i, selected_weight, dt);
				}
			}
		}

		// Maintain the independent pure latch for the legacy diagnostic modes.
		const auto body_change = integral.rotateVectorInverse(_acc_change.value);
		_health.motion(body_change, dt);
		const double weight = _health.weight(score, sample - _epoch);

		const bool position = _feedback && _position_selection.selected.id >= 0;
		const double applied_weight = _feedback ? selected_weight : weight;

		// Never apply both corrections or substitute pure tilt for an uncovered position sample.
		if (applied_weight > 0. && (!position || covered)) {
			matrix::Vector3d step{}, increment{};

			if (position) {
				const auto &enu = aided.step_enu;
				const matrix::Vector3d ned{enu(1), enu(0), -enu(2)};
				step = _frames.correction.rotateVectorInverse(ned);
				increment = aided.bias_frd;
				++_aided_updates;

			} else {
				step = kty::tiltStep(error, _limit, _p, applied_weight, dt);
				increment = kty::biasStep(_alignment, integral, step, _gyro.value, _i, false);
			}

			// Synchronize only the TD4 value with current force; the next gyro tick consumes the bias.
			const auto body_acc = integral.rotateVectorInverse(_acc.value);
			_acc_change.value = integral.rotateVector(body_change - (increment % body_acc));
			_bias += increment;
			_alignment = matrix::Quatd{matrix::AxisAngle<double>{step}} * _alignment;
			_alignment.normalize();

			if (!_alignment.isAllFinite() || !_bias.isAllFinite() || !_acc_change.value.isAllFinite()) {
				_restart = true;
				return;
			}
		}

		_qualified_alignment = sample;

		// Prediction coverage is separate from navigation selection and tilt aid.
		const int group = _feedback && !_output ? predictionGroup() : 0;

		if (_feedback) {
			if (_output) {
				if (!navigate(sample, imu.delta_angle_dt * 1.e-6, dt, _frames.attitude(_alignment * integral), specific_frd)) {
					resetPrediction();
					return;
				}
			} else
			{
				if (!_prediction.predict(_frames.attitude(_alignment * integral), specific_frd, dt, group)) {
					resetPrediction();
					return;
				}
				observePrediction(sample, dt, group);
			}

			if (_output) {
				const uint64_t now = hrt_absolute_time();
				const int id = _frames.selection.selected;
				const uint64_t mag = _frames.magnetic_seeded && id >= 0 && id < 3
						     ? _fields.slots[id].sample.timestamp_sample : 0;
#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
				const uint64_t accel_end = _accel_end;
				// A second queued sample does not make a fresh H743
				// control tick historical. At 800/400 Hz the next tick
				// can be observation only. Keep the paired age limit.
				constexpr bool backlog = false;
#else
				const uint64_t accel_end = sample;
				const bool backlog = _backlog || _imu.updated();
#endif
				const bool historical = buffered() && (backlog || sample > now || now - sample > kty::Timing::pair_age_us);
				_output->update(now, sample, _epoch, _frames.attitude(_alignment * integral),
						_prediction, *_errors, mag, _frames.health, buffered() ? &imu : nullptr, historical, accel_end, _frames.motion_enu);
			}
		}

#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
		if (++_steps == 250) {
			_steps = 0;
			const auto q = _alignment * integral;

			const auto attitude = _frames.attitude(q);
			const int selected = _frames.selection.selected;
			if (_mid) {
				if (_feedback) {
					for (int i = 0; i < 2; ++i) {
						const auto &e = _errors->channels[i];
						PX4_INFO("INS error %llu %d %d %llu %.8g %.8g %.8g", (unsigned long long)sample,
							 first_gps_slot + i, e.group, (unsigned long long)e.history_time,
							 e.previous.norm(), e.position.value.norm(), e.velocity.value.norm());
					}

					const int xy = _errors->xy.index;
					const int z = _errors->z.index;
					PX4_INFO("INS sources %llu %d %d", (unsigned long long)sample,
						 xy < 0 ? -1 : first_gps_slot + xy, z < 0 ? -1 : first_gps_slot + z);
					PX4_INFO("INS writes %llu %u", (unsigned long long)sample, (unsigned)_errors->corrections);
					const auto &p = _prediction.position;
					const auto &v = _prediction.velocity;
					PX4_INFO("INS preview %llu %d cm %.6f %.6f %.6f vel %.6f %.6f %.6f",
						 (unsigned long long)sample, group, p(0), p(1), p(2), v(0), v(1), v(2));
					PX4_INFO("PVT feedback %llu %u %.9g", (unsigned long long)sample, (unsigned)_aided_updates, _bias.norm());
				}

				const auto &candidate = _position_selection.selected;
				PX4_INFO("PVT gate %llu weight %.9g latch %d",
					 (unsigned long long)sample, selected_weight, (int)_selected_latched);
				PX4_INFO("PVT choice %llu slot %d group %d score %.9g pure %.9g",
					 (unsigned long long)sample, candidate.id, candidate.group, candidate.score, score);
				PX4_INFO("PVT aided %llu %d %.9g %.9g %.9g",
					 (unsigned long long)sample, (int)covered, aided.residual_enu.norm(),
					 aided.step_enu.norm(), aided.bias_frd.norm());
			}

			PX4_INFO("heading health %llu slot %d %.7g", (unsigned long long)sample, selected, (double)_frames.health);

			if (selected >= 0 && _frames.initial >= 0) {
				PX4_INFO("heading attitude %llu slot %d %.7f %.7f %.7f %.7f", (unsigned long long)sample,
					 selected, attitude(0), attitude(1), attitude(2), attitude(3));
			}

			if (_history) {
				for (unsigned j = 0; j < 2; ++j) {
					const auto &slot = _positions[j];
					const auto &arm = _arms[j];

					const auto &track = _position_tracks[j];

					if (slot.device) {
						PX4_INFO("PVT score %d covered %d mature %d value %.8g",
							 (int)slot.device, (int)track.health.covered, (int)track.health.mature,
							 track.health.score);
						PX4_INFO("PVT track %d count %u group %u delay %.7f TD %.5f %.5f %.5f",
							 (int)slot.device, (unsigned)track.count, (unsigned)track.group,
							 track.delay, track.td.value(0), track.td.value(1), track.td.value(2));
					}

					if (arm.ready) {
						PX4_INFO("PVT arm %d %llu %llu offset %.3f %.3f %.3f",
							 (int)slot.device, (unsigned long long)arm.stamp, (unsigned long long)arm.gyro_stamp,
							 arm.offset(0), arm.offset(1), arm.offset(2));
						PX4_INFO("PVT corrected %d cm %.3f %.3f %.3f vel %.3f %.3f %.3f",
							 (int)slot.device, arm.position(0), arm.position(1), arm.position(2),
							 arm.velocity(0), arm.velocity(1), arm.velocity(2));
					}

					if (slot.device) {
						const auto &r = slot.result;
						PX4_INFO("PVT %d valid %d xyz %d hp %d trust %.1f %.1f ENU %.1f %.1f %.1f",
							 (int)slot.device, (int)r.available, (int)r.xyz, (int)r.precise,
							 r.xy, r.z, r.east, r.north, r.up);

						if (r.available) {
							PX4_INFO("PVT map %d cm %.3f %.3f %.3f dt %.6f target %.6f",
								 (int)slot.device, slot.local.east, slot.local.north, slot.local.up,
								 slot.local.interval, slot.targetDelay());
						}
					}
				}

				// MAX GPS default delay probe only. Log the actual sample age independently.
				const auto *past = _history->lookup(static_cast<double>(0.1f), 1.e6 / _last_gyro_dt_us);

				if (past) {
					PX4_INFO("gyro history %llu %llu dt %u norm %.8g", (unsigned long long)sample,
						 (unsigned long long)past->time_us, (unsigned)_last_gyro_dt_us, (double)past->rotation.norm());
				}
			}

			for (int i = 0; i < 3; ++i) {
				const auto &slot = _fields.slots[i];

				if (slot.sample.timestamp_sample && _fields.configured()) {
					PX4_INFO("mag slot %d device %u score %.7g initial %d", i, (unsigned)slot.sample.device_id,
						 slot.score, _frames.initial);
				}
			}

			const auto &primary = _fields.slots[0];

			if (primary.sample.timestamp_sample && primary.initialized && _frames.magnetic_seeded && !_frames.dao_connected) {
				const auto &rotation = _frames.correction;
				const double yaw = matrix::wrap_pi(2. * atan2(rotation(3), rotation(0)));
				PX4_INFO("mag score %.9g span %.9g", primary.score, primary.high - primary.low);
				PX4_INFO("mag selected %d yaw %.12g offset %.12g", (int)(selected == 0), yaw, _frames.selection.offset);
				PX4_INFO("mag attitude %llu %.9g %.9g %.9g %.9g", (unsigned long long)sample,
					 attitude(0), attitude(1), attitude(2), attitude(3));
			}

			if (primary.sample.timestamp_sample) {
				const auto field = _alignment.rotateVector(primary.tracker.value);
				PX4_INFO("mag track %llu %.8g %.8g %.8g", (unsigned long long)primary.sample.timestamp_sample,
					 field(0), field(1), field(2));
			}

			PX4_INFO("init %u heading pending motion %.8g %.8g", (unsigned)_initialization,
				 _health.width_min, _health.width_max);
			PX4_INFO("pure acc score %.6g weight %.6g latch %d", score, weight, (int)_health.latched);
			PX4_INFO("ground bias %.8g %.8g %.8g change %.8g", _bias(0), _bias(1), _bias(2), _acc_change.value.norm());
			PX4_INFO("tilt track %llu %.7f %.7f %.7f %.7f", (unsigned long long)sample,
				 q(0), q(1), q(2), q(3));
		}
#endif
	}

	matrix::Quatd _alignment{};
	uint16_t _steps{};
	float _p{}, _i{}, _limit{}, _gyro_limit{};
	matrix::Vector3d _bias{}, _previous_acc{};
	uint64_t _epoch{};
	uint64_t _previous_acc_end{}, _clip_accel_end{};
	bool _clip_tail{}, _reject_tail{}, _joined_clip{};
	uint64_t _last_clip{}, _prior_clip{};
	uint8_t _diagnostic_run{};
	bool _last_finite_clip{};
	float _gain{}, _mag_gain{};
	kty::MagneticInputs _fields{};
	kty::MagneticPeak _mag_peak{};
	int _mag_count{1};
	uORB::Subscription _mag_sub[4]{
		{ORB_ID(vehicle_magnetometer), 0}, {ORB_ID(vehicle_magnetometer), 1},
		{ORB_ID(vehicle_magnetometer), 2}, {ORB_ID(vehicle_magnetometer), 3}
	};
	static constexpr uint16_t fast_samples = 3000;
	static constexpr uint16_t tilt_aligned = 20000; // Heading still pending, not MS_Ready.
	uint16_t _initialization{};
	kty::TrackingDifferentiator _acc{}, _gyro{}, _acc_change{};
	perf_counter_t _epochs{perf_alloc(PC_COUNT, "kty: IMU epochs")};
	perf_counter_t _tracking{perf_alloc(PC_COUNT, "kty: nominal TD4")};
	kty::GyroHistory *_history{};
	uint32_t _last_gyro_dt_us{};
	matrix::Quatf _q{};
	vehicle_imu_s _last{};
	bool _feedback{};
	kty::NavigationOutput *_output{};
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
	bool buffered() const { return _output && _output->vehicle_enabled; }
	bool _backlog{};
	perf_counter_t _caught{perf_alloc(PC_COUNT, "kty: buffered history")};
#endif
	kty::NavigationErrors *_errors{};
	kty::InertialPrediction _prediction{};
	uint32_t _aided_updates{};
	bool _have_sequence{};
	uint32_t _sequence{};
	bool _restart{true};
	bool _reselect{true};
	sensor_selection_s _ids{};
	uORB::Subscription _selection{ORB_ID(sensor_selection)};
	uORB::SubscriptionCallbackWorkItem _imu;
	perf_counter_t _accepted{perf_alloc(PC_COUNT, "kty: accepted")};
	perf_counter_t _invalid{perf_alloc(PC_COUNT, "kty: dropped")};
};

ModuleBase::Descriptor KtyEstimator::desc{spawn, unknown, usage};

extern "C" __EXPORT int kty_estimator_main(int argc, char *argv[])
{
	return ModuleBase::main(KtyEstimator::desc, argc, argv);
}
