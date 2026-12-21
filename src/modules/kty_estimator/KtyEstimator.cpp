#include "AidedTilt.hpp"
#include "MagneticInputs.hpp"
#include "DaoTrack.hpp"
#include "HeadingFrames.hpp"
#include "DaoInput.hpp"
#include "PvtInput.hpp"
#include "PvtLever.hpp"
#include "PositionTrack.hpp"
#include "NavigationErrors.hpp"
#include "NavigationOutput.hpp"
#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
#include "NavigationCycle.hpp"
#include <uORB/topics/vehicle_air_data.h>
#endif
#include <uORB/topics/kty_imu.h>
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
#if defined(KTY_SITL_RECEIPTS)
#include <uORB/topics/kty_estimator_receipt.h>
#endif
#include <uORB/topics/kty_flight_state.h>
#include <cstdlib>
#include <lib/drivers/device/Device.hpp>
#include <drivers/drv_sensor.h>
#include <uORB/topics/sensor_gps.h>
#endif
#include "PositionSelection.hpp"
#include <uORB/topics/kty_gnss_pvt.h>
#include <uORB/topics/kty_gnss_baseline.h>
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

		if (vehicle) {
			const char *stop = std::getenv("PX4_KTY_X500_STOP");
			const char *model = std::getenv("PX4_SIM_MODEL");

			const char *flight = std::getenv("PX4_KTY_X500_FLIGHT");

			if ((!stop || strcmp(stop, "1")) && (!flight || strcmp(flight, "1"))) {
				return PX4_ERROR;
			}

			if (!model || strcmp(model, "gz_x500") != 0) {
				PX4_ERR("vehicle probe requires gz_x500 profile");
				return PX4_ERROR;
			}
		}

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

			if (history) {
				if (!instance->configureDao() || !instance->configurePvt()) {
					PX4_ERR("invalid PVT/DAO binding or geometry");
					delete instance;
					return PX4_ERROR;
				}

#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
				if (gazebo) {
					if (instance->_positions[0].device || instance->_positions[1].device ||
					    instance->_dao[0].device || instance->_dao[1].device || instance->_arms[0].configured()) {
						PX4_ERR("Gazebo requires unbound receivers and zero standard lever arm");
						delete instance;
						return PX4_ERROR;
					}

					device::Device::DeviceId id{};
					id.devid_s.bus_type = device::Device::DeviceBusType_SIMULATION;
					id.devid_s.devtype = DRV_GPS_DEVTYPE_SIM;
					id.devid_s.bus = 1;
					id.devid_s.address = 1;
					instance->_positions[0].device = id.devid;
					instance->_gazebo = true;

#if defined(KTY_SITL_RECEIPTS)
					if (vehicle) {
						instance->_input_receipts.advertise();
					}
#endif
				}

#endif
				if (instance->_positions[0].device || instance->_positions[1].device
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
					const char *flight = std::getenv("PX4_KTY_X500_FLIGHT");
					const char *stop = std::getenv("PX4_KTY_X500_STOP");
					instance->_flight_profile = vehicle && flight && !strcmp(flight, "1") && !(stop && !strcmp(stop, "1"));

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
		PX4_INFO("Gazebo GPS: %s; estimator aliases: %s", _gazebo ? "on" : "off", _output ? "on" : "off");
		perf_print_counter(_caught);
		PX4_INFO("PVT flight reports: %u fresh, %u airborne", _flight_reports.load(), _air_reports.load());
		PX4_INFO("vehicle probe: %s", _output && _output->vehicle_enabled ? "on (stop only)" : "off");
#else
		PX4_INFO("bench navigation publisher: %s", _output ? "enabled" : "disabled");
#endif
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
		PRINT_MODULE_USAGE_PARAM_FLAG('d', "Probe PVT, DAO and gyro history", true);
#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
		PRINT_MODULE_USAGE_PARAM_FLAG('b', "H743 bench: publish KTY navigation; no actuator authority", true);
#endif
		PRINT_MODULE_USAGE_PARAM_FLAG('f', "Ground diagnostics with continuous PVT feedback, no publication", true);
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
		PRINT_MODULE_USAGE_PARAM_FLAG('v', "x500 STOP/FLIGHT SITL: mirror KTY navigation to vehicle topics", true);
		PRINT_MODULE_USAGE_PARAM_FLAG('g', "SITL estimator aliases using only native simulated GPS for PVT", true);
		PRINT_MODULE_USAGE_PARAM_FLAG('n', "SITL navigation probe on estimator aliases only", true);
#endif
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return 0;
	}

	static int unknown(int, char **) { usage(nullptr); return PX4_ERROR; }

private:
	kty::DaoInput _dao[2]{};
	kty::DaoTrack _tracks[2]{};
	kty::HeadingFrames _frames{};
	px4::atomic<unsigned> _queue_gap{0}, _raw_gap{0}, _time_gap{0}, _cal_change{0}, _source_change{0}, _other{0};
	px4::atomic<int> _slot{-1};
#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
	uint64_t _accel_end{};
	static constexpr bool buffered() { return true; }
#endif

	// One shared correction for the calibrated magnetometer and both UBX receivers.
	void trackHeading([[maybe_unused]] uint64_t sample, double dt)
	{
		kty::HeadingSelection::Source sources[kty::HeadingSelection::count]{};
		unsigned mask = 0;

		double previous[3]{};

		for (int i = 0; i < 3; ++i) {
			auto &slot = _fields.slots[i];

			if (!slot.sample.timestamp_sample) {
				continue;
			}

			const auto field = _alignment.rotateVector(slot.tracker.value);

			if (!field.isAllFinite() || hypot(field(0), field(1)) <= 1.e-6) {
				slot.initialized = false;
				continue;
			}

			if (!slot.initialized) {
				if (!_frames.initial_scan_done && !_frames.magnetic_seeded) {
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
			slot.updateScore(residual, field.norm(), dt);
			sources[i] = {slot.score, residual};
			previous[i] = slot.last_angle;
			mask |= 1u << i;
		}

		if (!_frames.initial_scan_done) {
			// MS_AttitudeHeading 0x3194: no retry, including the no-magnetometer path.
			_frames.initial_scan_done = true;
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
			PX4_INFO("heading scan %llu initial %d", (unsigned long long)sample, _frames.initial);
#endif
			return;
		}

		const auto correction = _frames.correction * _alignment;

		for (int i = 0; _history && i < 2; ++i) {
			if (!_dao[i].device) {
				continue;
			}

			auto &track = _tracks[i];

			if (track.step(_dao[i], *_history, correction, dt, 1.e6 / _last_gyro_dt_us, _mag_gain, _epoch)) {
				const int id = kty::HeadingSelection::first_dao + i;
				sources[id] = {track.score, track.angle};
				mask |= 1u << id;
			}
		}

		const bool slam[2]{};
		kty::TrackingDifferentiator *td[2]{&_tracks[0].td, &_tracks[1].td};
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
		const int prior = _frames.selection.selected;
		const bool connected = _frames.dao_connected;
#endif
		[[maybe_unused]] const double delta = _frames.step(sources, dt, false, slam, previous, td, mask);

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

	uORB::Subscription _baseline[2]{
		{ORB_ID(kty_gnss_baseline), 0}, {ORB_ID(kty_gnss_baseline), 1}
	};

	bool configureDao()
	{
		if (param_get(param_find("KTY_DAO1_ID"), &_dao[0].device) != PX4_OK ||
		    param_get(param_find("KTY_DAO1_X"), &_dao[0].forward) != PX4_OK ||
		    param_get(param_find("KTY_DAO1_Y"), &_dao[0].left) != PX4_OK ||
		    param_get(param_find("KTY_DAO1_Z"), &_dao[0].up) != PX4_OK ||
		    param_get(param_find("KTY_DAO1_DLY"), &_dao[0].delay) != PX4_OK ||
		    param_get(param_find("KTY_DAO2_ID"), &_dao[1].device) != PX4_OK ||
		    param_get(param_find("KTY_DAO2_X"), &_dao[1].forward) != PX4_OK ||
		    param_get(param_find("KTY_DAO2_Y"), &_dao[1].left) != PX4_OK ||
		    param_get(param_find("KTY_DAO2_Z"), &_dao[1].up) != PX4_OK ||
		    param_get(param_find("KTY_DAO2_DLY"), &_dao[1].delay) != PX4_OK) {
			return false;
		}

		for (const auto &slot : _dao) {
			if (slot.device && !slot.configured()) {
				return false;
			}
		}

		return !_dao[0].device || _dao[0].device != _dao[1].device;
	}

	kty::AccMidHistory *_mid{};
	kty::PositionSelection _position_selection{};
	bool _selected_latched{};
	static constexpr int first_gps_slot = 6;
	kty::PositionTrack _position_tracks[2]{};
	kty::PvtLever _arms[2]{};
	kty::PvtInput _positions[2]{};
	uORB::Subscription _pvt[2]{
		{ORB_ID(kty_gnss_pvt), 0}, {ORB_ID(kty_gnss_pvt), 1}
	};

	bool configurePvt()
	{
		auto &normal = _positions[0].device;
		auto &mobile = _positions[1].device;
		const bool ok = param_get(param_find("KTY_PVT_STD_ID"), &normal) == PX4_OK
		       && param_get(param_find("KTY_PVT_MOB_ID"), &mobile) == PX4_OK
		       && param_get(param_find("KTY_PVT_STD_X"), &_arms[0].forward) == PX4_OK
		       && param_get(param_find("KTY_PVT_STD_Y"), &_arms[0].left) == PX4_OK
		       && param_get(param_find("KTY_PVT_STD_Z"), &_arms[0].up) == PX4_OK
		       && param_get(param_find("KTY_PVT_MOB_X"), &_arms[1].forward) == PX4_OK
		       && param_get(param_find("KTY_PVT_MOB_Y"), &_arms[1].left) == PX4_OK
		       && param_get(param_find("KTY_PVT_MOB_Z"), &_arms[1].up) == PX4_OK
		       && normal >= 0 && mobile >= 0 && (!normal || normal != mobile);

		for (auto &position : _positions) {
			for (const auto &dao : _dao) {
				if (dao.device && dao.device == position.device) {
					position.delay = dao.delay;
				}
			}
		}

		for (const auto &arm : _arms) {
			if (!PX4_ISFINITE(arm.forward) || !PX4_ISFINITE(arm.left) || !PX4_ISFINITE(arm.up)) {
				return false;
			}
		}

		return ok;
	}

#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
	bool _gazebo{}, _flight_profile{};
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

	uORB::Subscription _flight_state{ORB_ID(kty_flight_state)};
	px4::atomic<unsigned> _flight_reports{0}, _air_reports{0};
	uORB::Subscription _sim_gps{ORB_ID(sensor_gps)};

	// GZBridge::navSatCallback after addGpsNoise. Never advertise simulated UBX.
	void updateGazeboGps()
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

			if (g.device_id != static_cast<uint32_t>(slot.device) || g.timestamp_sample != g.timestamp ||
			    g.timestamp < _epoch || g.timestamp > now || now - g.timestamp > 2000000ULL ||
			    g.timestamp <= slot.receipt || g.fix_type != 3 || !g.vel_ned_valid ||
			    !(fabs(g.latitude_deg) <= 90. && fabs(g.longitude_deg) <= 180. &&
			      fabsf(g.altitude_msl_m) <= 2.e6f && fabsf(g.vel_n_m_s) <= 2.e6f &&
			      fabsf(g.vel_e_m_s) <= 2.e6f && fabsf(g.vel_d_m_s) <= 2.e6f &&
			      g.eph > 0.f && g.eph <= 2.e6f && g.epv > 0.f && g.epv <= 2.e6f)) {
				slot.resetTracking();

			} else {
				kty_gnss_pvt_s p{};
				p.device_id = g.device_id;
				p.receiver_epoch = _epoch;
				p.timestamp = g.timestamp;
				p.has_pvt = true;
				p.fix_type = 3;
				p.flags = 1; // valid autonomous fix only
				p.num_sv = g.satellites_used;
				p.latitude_e7 = lround(g.latitude_deg * 1.e7);
				p.longitude_e7 = lround(g.longitude_deg * 1.e7);
				p.altitude_msl_mm = lround(static_cast<double>(g.altitude_msl_m) * 1000.);
				p.velocity_ned_mm_s[0] = lround(static_cast<double>(g.vel_n_m_s) * 1000.);
				p.velocity_ned_mm_s[1] = lround(static_cast<double>(g.vel_e_m_s) * 1000.);
				p.velocity_ned_mm_s[2] = lround(static_cast<double>(g.vel_d_m_s) * 1000.);
				p.h_acc_mm = lround(static_cast<double>(g.eph) * 1000.);
				p.v_acc_mm = lround(static_cast<double>(g.epv) * 1000.);
				kty_flight_state_s state{};
				const bool fresh = buffered() && _flight_state.copy(&state)
						   && kty::PvtInput::freshFlight(state.timestamp_sample, state.timestamp, _epoch,
								   _last.timestamp_sample, now);
				const bool flight = fresh && state.airborne;
				_flight_reports.fetch_add(fresh);
				_air_reports.fetch_add(flight);
				slot.observe(p, now, _epoch, false, flight);

				if (_output && !_arms[0].configured() && slot.receipt == g.timestamp) {
					_output->gps = &slot;
					_output->gps_eph = g.eph;
					_output->gps_speed_accuracy = g.s_variance_m_s;
				}
			}
		}

		if (!slot.result.available || (_position_tracks[0].epoch && _position_tracks[0].xyz != slot.result.xyz)) {
			_position_tracks[0] = {};
		}
	}

#endif

	void updatePvt()
	{
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
		if (_gazebo) {
			if (!_backlog) {
				updateGazeboGps();
			}

			return;
		}

#endif
		for (auto &sub : _pvt) {
			kty_gnss_pvt_s packet{};

			for (unsigned i = 0; i < kty_gnss_pvt_s::ORB_QUEUE_LENGTH; ++i) {
				const auto generation = sub.get_last_generation();

				if (!sub.update(&packet)) {
					break;
				}

				const auto now = hrt_absolute_time();

				for (unsigned j = 0; j < 2; ++j) {
					auto &slot = _positions[j];

					if (!slot.device || packet.device_id != static_cast<uint32_t>(slot.device)) {
						continue;
					}

					const auto prior = slot.state.last;
					// Ground-only diagnostic until the MAX flight state is available.
					slot.observe(packet, now, _epoch, j == 1, false);
#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
					if (slot.state.last != prior && slot.state.last == packet.timestamp) {
						_accuracy[j][0] = static_cast<float>(packet.h_acc_mm) * .001f;
						_accuracy[j][1] = static_cast<float>(packet.s_acc_mm_s) * .001f;
					}
#endif

					if (!slot.result.available || sub.get_last_generation() != generation + 1u ||
					    (_position_tracks[j].epoch && _position_tracks[j].xyz != slot.result.xyz)) {
						_position_tracks[j] = {};
					}

					if (!slot.state.last || _initialization != tilt_aligned ||
					    (!_frames.magnetic_seeded && !_frames.dao_connected)) {
						_arms[j].clear();

					} else if (_arms[j].configured() && prior != slot.state.last) {
						_arms[j].update(slot, *_history, _frames.attitude(_alignment),
								_last.timestamp_sample, sub.get_last_generation() != generation + 1u);
					}
				}
			}
		}

		for (unsigned j = 0; j < 2; ++j) {
			_positions[j].expire(hrt_absolute_time());

			if (!_positions[j].state.last) {
				_arms[j].clear();
			}
		}
	}

	void trackPositions(uint64_t sample, double dt)
	{
		// Gyro-relative FRD to the initial Z-up basis, before tilt or heading correction.
		_mid->push(kty::accMid(_acc.value));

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

			const auto velocity = arm.configured() ? arm.velocity : matrix::Vector3d{r.east, r.north, r.up};
			track.step(sample, dt, _gain, slot.epoch, slot.state.last, r.xyz, slot.targetDelay(), velocity);

			if (track.epoch) {
				track.health.update(*_mid, track.delay, track.td.value, sample - track.started, dt);
			}
		}
	}

	void updateDao()
	{
		for (auto &sub : _baseline) {
			kty_gnss_baseline_s packet{};

			if (sub.update(&packet)) {
				for (auto &slot : _dao) {
					slot.observe(packet, hrt_absolute_time(), _epoch);
				}
			}
		}

		for (auto &slot : _dao) {
			slot.expire(hrt_absolute_time());
		}
	}

	void Run() override
	{
		if (should_exit()) {
			_imu.unregisterCallback();
			ScheduleClear();
			exit_and_cleanup(desc);
			return;
		}

		ScheduleDelayed(50000);
#if defined(CONFIG_ARCH_BOARD_PX4_SITL) || defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
		if (buffered()) {
			for (unsigned i = 0; i < kty_imu_s::ORB_QUEUE_LENGTH && _imu.updated(); ++i) {
				processImu();

				if (_reselect) {
					return;
				}
			}

			if (_imu.updated()) {
				ScheduleNow();
			}

			return;
		}

#endif
		processImu();
	}

	void processImu()
	{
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

		vehicle_imu_s imu{};
		const auto generation = _imu.get_last_generation();

		bool sequence_gap = false;
#if defined(CONFIG_ARCH_BOARD_PX4_SITL) || defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
		if (buffered()) {
			kty_imu_s packet{};

			if (!_imu.update(&packet)) {
				return;
			}

			imu = packet.imu;
			sequence_gap = _have_sequence && packet.sequence != _sequence + 1u;
			_sequence = packet.sequence;
			_have_sequence = true;
#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
			_accel_end = packet.accel_end;

			if (packet.data_gap || !_accel_end || _accel_end > imu.timestamp || _accel_end < imu.delta_velocity_dt) {
				_raw_gap.fetch_add(1);
				_restart = true;
				perf_count(_invalid);
				return;
			}
#else
			_backlog = _imu.updated() || hrt_elapsed_time(&imu.timestamp_sample) > 2500;

			if (_backlog) {
				perf_count(_caught);
			}
#endif

		} else
#endif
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

		const double acc_dt = imu.delta_velocity_dt * 1.e-6;
		const double gyro_dt = imu.delta_angle_dt * 1.e-6;
		const matrix::Vector3d acceleration = matrix::Vector3d{imu.delta_velocity[0], imu.delta_velocity[1],
						     imu.delta_velocity[2]} / acc_dt;
		const matrix::Vector3d gyro = matrix::Vector3d{delta(0), delta(1), delta(2)} / gyro_dt;

		const bool queue_gap = sequence_gap || _imu.get_last_generation() != generation + 1u;
		const bool calibration = imu.gyro_calibration_count != _last.gyro_calibration_count
					 || imu.accel_calibration_count != _last.accel_calibration_count;
		const bool time_gap = _last.timestamp_sample && imu.timestamp_sample - _last.timestamp_sample > 2ULL * imu.delta_angle_dt;

		if (_restart || queue_gap || calibration || time_gap) {
			_queue_gap.fetch_add(queue_gap);
			_cal_change.fetch_add(calibration && _last.timestamp_sample);
			_time_gap.fetch_add(time_gap);
			_other.fetch_add(_restart && !queue_gap && !calibration && !time_gap);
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
			_frames = {};

			if (_history) {
				_history->reset();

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

				for (auto &track : _tracks) {
					track = {};
				}

				for (auto &slot : _dao) {
					slot.available = false;
					slot.stamp = slot.good = slot.pvt = 0;
				}
			}

			_q = matrix::Quatf{};
			_acc = {};
			_gyro = {};
			_acc_change = {};
			_fields.reset();
			_initialization = 0;
			_health = {};
			_position_selection = {};
			_selected_latched = false;
			_bias.zero();
			_aided_updates = 0;
			resetPrediction();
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
					updatePvt();
				}

				if (_dao[0].device || _dao[1].device) {
					updateDao();
				}
			}
		}

		// At this stage the acceleration frame is gyro-relative, not earth-aligned.
		const matrix::Quatd relative{_q(0), _q(1), _q(2), _q(3)};
		const matrix::Vector3d rotated = relative.rotateVector(acceleration);

		if (!_restart) {
#if defined(CONFIG_ARCH_BOARD_PX4_SITL)
			if (_backlog) {
				// Advance cached magnetic tracking without applying a newer report to history.
				_fields.update(relative, imu.timestamp_sample, gyro_dt, _mag_gain);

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
				_restart = !_acc_change.update((rotated - _previous_acc) / acc_dt, acc_dt, _gain);

				if (!_restart) {
					if (_mid) {
						trackPositions(imu.timestamp_sample, acc_dt);
					}

					updateTilt(imu, acc_dt, acceleration);
				}
			}
		}

		_previous_acc = rotated;
		_last = imu;
		perf_count(_restart ? _invalid : _accepted);
	}

	// Diagnostic only. PX4 has already calibrated and rotated the selected field into FRD.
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

		_fields.update(relative, now, dt, _mag_gain);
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

#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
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
		_air = {};
		_baro_start = 0;
		_interval = 0.;
		_gate[2] = {};
		_peer[2] = {};
		_cycle.vertical = {};
		_errors->accumulated(2) = 0.;
		_errors->vertical_origin = false;
	}

	uint64_t updateBaro()
	{
		vehicle_air_data_s a{};
		const bool updated = _air_data.update(&a);
		// A report published during the copy must not look future-dated.
		// Use one post-copy time for expiry and this navigation cycle.
		const auto now = hrt_absolute_time();

		if (_air.timestamp_sample && now - _air.timestamp_sample > 250000) { resetBaro(); }

		if (!updated) { return now; }

		if (!a.baro_device_id || !a.timestamp_sample || a.timestamp_sample < _epoch
		    || a.timestamp_sample > a.timestamp || a.timestamp > now || now - a.timestamp_sample > 250000
		    || !(a.baro_pressure_pa > 0.f) || !PX4_ISFINITE(a.baro_pressure_pa)
		    || !PX4_ISFINITE(a.baro_alt_meter) || a.timestamp_sample <= _air.timestamp_sample) {
			resetBaro();
			return now;
		}

		if (_air.timestamp_sample && (a.baro_device_id != _air.baro_device_id
		    || a.calibration_count != _air.calibration_count
		    || fabsf(a.baro_alt_meter - _air.baro_alt_meter) > 2.f)) {
			resetBaro();
		}

		if (!_baro_start) {
			_baro_start = a.timestamp_sample;
			_baro_zero = a.baro_alt_meter;
		} else {
			_interval = (a.timestamp_sample - _air.timestamp_sample) * 1.e-6;
		}

		_air = a;
		return now;
	}

	// The same MAX bank owns prediction, delayed observations, Z then XY
	// feedback and the single decimated history write. No GPS requirement for Z.
	bool navigate(double dt, const matrix::Quatd &attitude, const matrix::Vector3d &force)
	{
		auto &nav = *_errors;
		const auto now = updateBaro();
		if (!_cycle.predictPx4(nav, _prediction, attitude, force, dt)) { return false; }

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

		for (unsigned i = 0; i < 2; ++i) {
			auto &gate = _gate[i];
			const auto session = gate.updateReceiver(_positions[i], _arms[i], _peer[i], now);
			// Local height always has the barometric datum. Do not integrate
			// GNSS MSL height as though it were relative to that datum.
			gate.z = false;
			_cycle.observe(6 + i, gate, _peer[i], _slot_data[i], usablePvt(i) ? session : 0, nav, hz, now);
		}

		const auto result = _cycle.stepPx4(nav, _prediction, now, hz, 0., *_history,
						  1.e6 / _last_gyro_dt_us, _frames, _alignment);
		// MS_Position +0x50f8: a wide Z source need not keep the offset
		// stability latch set. Publish only its current, selected correction.
		const auto &vertical = _cycle.vertical;
		const bool baro_ready = result.z.correct && _gate[2].outer && vertical.acquired
					&& vertical.primary == 4 && _peer[2].stability.axis[2].present;
		nav.z.index = baro_ready ? 4 : -1;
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

		if (nav.xy.index < 0 || nav.z.index < 0 || !_positions[nav.xy.index].result.xyz) {
			nav.vertical_origin = false;
		}

		return _prediction.position.isAllFinite() && _prediction.velocity.isAllFinite()
		       && _cycle.vertical.feedback.body_bias.isAllFinite();
	}

	float _accuracy[2][2]{};
#endif

	void resetPrediction()
	{
		if (_output) {
			_output->interrupted = true;
			_output->last_heading_aid = 0;
		}

		_prediction = {};

		if (_errors) {
			_errors->reset();
#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
			resetBaro();
			_cycle.horizontal = {};
			for (int i = 0; i < 2; ++i) {
				_gate[i] = {};
				_peer[i] = {};
			}
#endif
		}
	}

	bool usablePvt(int i) const
	{
		const auto &slot = _positions[i];
		const auto &arm = _arms[i];
#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
		if (_output && (!slot.receipt || hrt_elapsed_time(&slot.receipt) > 250000)) {
			return false;
		}
#endif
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
		const bool tilt_valid = ratio > 0.9 && ratio < 1.1;

		// MAX calls MS_AttitudeHeading before selecting the position correction.
		// Consume this tick's heading, but project heading inputs with the prior tilt.
		if (tilt_valid) {
			trackHeading(sample, imu.delta_angle_dt * 1.e-6);
			_slot.store(_frames.selection.selected);
		}

		if (_mid) {
			kty::PositionSelection::Round round(_position_selection.selected.id, score);

			for (int i = 0; i < 2; ++i) {
				const auto &track = _position_tracks[i];

				if (track.epoch && track.health.mature && track.health.covered) {
					round.offer(first_gps_slot + i, track.group, track.health.score);
				}
			}

			_position_selection.update(round);
			selected_weight = AccHealth::gate(_position_selection.selected.score, sample - _epoch, _selected_latched);
			const int index = _position_selection.selected.id - first_gps_slot;

			if (index >= 0 && index < 2 && selected_weight > 0.) {
				const auto &track = _position_tracks[index];
				const auto mid = _mid->read(track.delay, 1. / dt, covered);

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

		if (!tilt_valid) {
			resetPrediction();
			return;
		}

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

		// Prediction coverage is separate from navigation selection and tilt aid.
		const int group = _feedback ? predictionGroup() : 0;

		if (_feedback) {
#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
			if (_output) {
				if (!navigate(imu.delta_angle_dt * 1.e-6, _frames.attitude(_alignment * integral), specific_frd)) {
					resetPrediction();
					return;
				}
			} else
#endif
			{
				if (!_prediction.predict(_frames.attitude(_alignment * integral), specific_frd, dt, group)) {
					resetPrediction();
					return;
				}
				observePrediction(sample, dt, group);
			}
#if defined(CONFIG_ARCH_BOARD_MICOAIR_H743_V2)
			if (_output) {
				const auto now = hrt_absolute_time();
				const int selected = _frames.selection.selected;
				const auto mag = selected >= 0 && selected < 3 ? _fields.slots[selected].sample.timestamp_sample : 0;
				const bool heading = tilt_valid && _frames.magnetic_seeded && mag && now >= mag && now - mag <= 250000
						     && _frames.health > 0.f && now >= sample && now - sample <= 2500;
				_output->heading_aided = heading;
				_output->update(now, sample, _epoch, _frames.attitude(_alignment * integral),
						_prediction, *_errors, heading, &imu, false, _accel_end);
			}
#elif defined(CONFIG_ARCH_BOARD_PX4_SITL)

			if (_output) {
				// Only a completed heading scan can renew the diagnostic propagation window.
				const bool heading = _output->headingAvailable(sample, tilt_valid && _frames.selection.selected >= 0,
						     _frames.health);
				const auto now = hrt_absolute_time();

				// Never extend flight authority with the STOP heading propagation window.
				const auto mag_stamp = _fields.slots[0].sample.timestamp_sample;
				_output->heading_aided = _flight_profile && heading && _frames.magnetic_seeded
						       && _frames.selection.selected == 0 && mag_stamp && now - mag_stamp <= 250000;
				const bool historical = buffered() && (_backlog || _imu.updated() || now - sample > 2500);
				_output->update(now, sample, _epoch, _frames.attitude(_alignment * integral),
						_prediction, *_errors, heading, buffered() ? &imu : nullptr, historical);
			}

#endif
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

				for (const auto &slot : _dao) {
					if (slot.device) {
						const auto *fixed = _history->lookup(slot.delay, 1.e6 / _last_gyro_dt_us);
						const auto *paired = _history->atReceipt(slot.stamp, slot.delay);
						PX4_INFO("DAO %d valid %d ENU %.0f %.0f %.0f history %d", (int)slot.device,
							 (int)slot.available, slot.east_cm, slot.north_cm, slot.up_cm,
							 (int)(fixed != nullptr));
						PX4_INFO("DAO time %d pvt %llu rel %llu fixed %llu paired %llu", (int)slot.device,
							 (unsigned long long)slot.pvt, (unsigned long long)slot.stamp,
							 (unsigned long long)(fixed ? fixed->time_us : 0),
							 (unsigned long long)(paired ? paired->time_us : 0));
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
	float _gain{}, _mag_gain{};
	kty::MagneticInputs _fields{};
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
