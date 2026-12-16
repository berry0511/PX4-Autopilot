#include "DaoTrack.hpp"
#include "HeadingFrames.hpp"
#include "DaoInput.hpp"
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
	KtyEstimator() : ScheduledWorkItem(MODULE_NAME, px4::wq_configurations::INS1) {}
	~KtyEstimator() override
	{
		delete _history;
		perf_free(_tracking);
		perf_free(_accepted);
		perf_free(_invalid);
	}

	static int spawn(int argc, char **argv)
	{
		const bool history = argc == 2 && strcmp(argv[1], "-d") == 0;

		if (!history && argc != 1) {
			return usage(nullptr);
		}

		auto *instance = new KtyEstimator();

		if (instance) {
			if (param_get(param_find("KTY_ACC_TD4P"), &instance->_gain) != PX4_OK
			    || param_get(param_find("KTY_MAG_TD4P"), &instance->_mag_gain) != PX4_OK
			    || !PX4_ISFINITE(instance->_mag_gain) || instance->_mag_gain < .01f || instance->_mag_gain > 2.f
			    || param_get(param_find("KTY_ACC_CORR_P"), &instance->_p) != PX4_OK
			    || param_get(param_find("KTY_ACC_CORR_I"), &instance->_i) != PX4_OK
			    || !PX4_ISFINITE(instance->_i) || instance->_i < 0.f || instance->_i > 1.f
			    || param_get(param_find("KTY_ACC_ERR_MAX"), &instance->_limit) != PX4_OK
			    || !PX4_ISFINITE(instance->_p) || instance->_p < 0.f || instance->_p > 5.f
			    || !PX4_ISFINITE(instance->_limit) || instance->_limit < 0.f || instance->_limit > 3.14f
			    || !PX4_ISFINITE(instance->_gain) || instance->_gain < .01f || instance->_gain > 2.f) {
				PX4_ERR("invalid KTY estimator parameters");
				delete instance;
				return PX4_ERROR;
			}

			if (history) {
				if (!instance->configureDao()) {
					PX4_ERR("invalid DAO binding or geometry");
					delete instance;
					return PX4_ERROR;
				}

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
		PX4_INFO("input shadow only; no navigation output");
		PX4_INFO("TD4 base %.3f", (double)_gain);
		PX4_INFO("gyro history: %s", _history ? "enabled" : "off");
		perf_print_counter(_tracking);
		perf_print_counter(_accepted);
		perf_print_counter(_invalid);
		return 0;
	}

	static int usage(const char *)
	{
		PRINT_MODULE_USAGE_NAME("kty_estimator", "estimator");
		PRINT_MODULE_USAGE_COMMAND("start");
		PRINT_MODULE_USAGE_PARAM_FLAG('d', "Probe DAO input and gyro history", true);
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return 0;
	}

	static int unknown(int, char **) { usage(nullptr); return PX4_ERROR; }

private:
	kty::DaoInput _dao[2]{};
	kty::DaoTrack _tracks[2]{};
	kty::HeadingFrames _frames{};

	// Isolated dual-antenna diagnostic. No magnetic, SLAM or INS_FIXED input.
	void trackDao(double dt)
	{
		kty::HeadingSelection::Source sources[kty::HeadingSelection::count]{};
		const auto correction = _frames.correction * _alignment;
		unsigned mask = 0;

		for (int i = 0; i < 2; ++i) {
			auto &track = _tracks[i];

			if (track.step(_dao[i], *_history, correction, dt, 1.e6 / _last_gyro_dt_us, _mag_gain, _epoch)) {
				const int id = kty::HeadingSelection::first_dao + i;
				sources[id] = {track.score, track.angle};
				mask |= 1u << id;
			}
		}

		const bool slam[2]{};
		double unused_mag[3]{};
		kty::TrackingDifferentiator *td[2]{&_tracks[0].td, &_tracks[1].td};
		const int prior = _frames.selection.selected;
		const bool connected = _frames.dao_connected;
		const double delta = _frames.step(sources, dt, false, slam, unused_mag, td, mask);

		if (prior != _frames.selection.selected) {
			PX4_INFO("DAO switch %d to %d first %d delta %.9g", prior, _frames.selection.selected,
				 (int)(!connected && _frames.dao_connected), delta);
		}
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

		const double acc_dt = imu.delta_velocity_dt * 1.e-6;
		const double gyro_dt = imu.delta_angle_dt * 1.e-6;
		const matrix::Vector3d acceleration = matrix::Vector3d{imu.delta_velocity[0], imu.delta_velocity[1],
						     imu.delta_velocity[2]} / acc_dt;
		const matrix::Vector3d gyro = matrix::Vector3d{delta(0), delta(1), delta(2)} / gyro_dt;

		if (_restart || _imu.get_last_generation() != generation + 1u
		    || imu.gyro_calibration_count != _last.gyro_calibration_count
		    || imu.accel_calibration_count != _last.accel_calibration_count
		    || imu.timestamp_sample - _last.timestamp_sample > 2ULL * imu.delta_angle_dt) {
			if (_history) {
				_history->reset();
				_frames = {};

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
			_mag_sample = {};
			_initialization = 0;
			_health = {};
			_bias.zero();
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

				if (_dao[0].device || _dao[1].device) {
					updateDao();
				}
			}
		}

		// At this stage the acceleration frame is gyro-relative, not earth-aligned.
		const matrix::Quatd relative{_q(0), _q(1), _q(2), _q(3)};
		const matrix::Vector3d rotated = relative.rotateVector(acceleration);

		if (!_restart) {
			updateMag(relative, received, acc_dt);
		}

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
					updateTilt(imu.timestamp_sample, acc_dt);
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
		vehicle_magnetometer_s next{};

		if (_mag_sub.update(&next)) {
			if (next.device_id != _mag_sample.device_id || next.calibration_count != _mag_sample.calibration_count) {
				_mag_sample = {};
			}

			if (!next.device_id || !next.timestamp_sample || next.timestamp_sample > now
			    || next.timestamp_sample < _mag_sample.timestamp_sample || now - next.timestamp_sample > 2000000ULL
			    || !matrix::Vector3f{next.magnetometer_ga}.isAllFinite()) {
				_mag_sample = {};
				return;
			}

			if (!_mag_sample.timestamp_sample) {
				_mag_yaw = NAN;
				_mag = {};
				_mag.value = relative.rotateVector(matrix::Vector3d{next.magnetometer_ga[0], next.magnetometer_ga[1],
							next.magnetometer_ga[2]});
			}

			_mag_sample = next;
		}

		if (!_mag_sample.timestamp_sample || now < _mag_sample.timestamp_sample
		    || now - _mag_sample.timestamp_sample > 2000000ULL) {
			_mag_sample = {};
			return;
		}

		// Reproject the held body measurement at IMU cadence, not at magnetometer cadence.
		const auto &m = _mag_sample.magnetometer_ga;

		if (!_mag.update(relative.rotateVector(matrix::Vector3d{m[0], m[1], m[2]}), dt, _mag_gain)) {
			_mag_sample = {};
		}
	}

	// In FRD a stationary accelerometer points up. This is only a tilt
	// candidate: magnitude alone cannot rule out translation or resolve yaw.
	void seedTilt(uint64_t sample)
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
		PX4_INFO("tilt seed %llu %.7f %.7f %.7f %.7f", (unsigned long long)sample,
			 (double)candidate(0), (double)candidate(1), (double)candidate(2), (double)candidate(3));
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

		// No position candidate. A new IMU epoch also resets the gyro error timer.
		double weight(double score, uint64_t elapsed_us)
		{
			if (score > 0.) {
				latched = latched || elapsed_us > 5000000ULL;
				return score;
			}

			return latched ? 0. : 0.5;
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

	// Direct branch: transform the weighted P increment with the pre-update attitude.
	static matrix::Vector3d biasStep(const matrix::Quatd &alignment, const matrix::Quatd &integral,
				       const matrix::Vector3d &step, const matrix::Vector3d &gyro, double gain, bool in_flight)
	{
		constexpr double threshold = M_PI / 180.;

		if (!(gyro.norm_squared() < threshold * threshold)) {
			return {};
		}

		auto attitude = alignment * integral;
		attitude.normalize();
		return attitude.rotateVectorInverse(step) * (-gain * (in_flight ? 0.45 : 1.));
	}

	// Direct, unprojected MAX proportional branch.
	static matrix::Vector3d tiltStep(const matrix::Vector3d &error, double limit, double gain, double weight, double dt)
	{
		const double n2 = error.norm_squared();
		const double scale = n2 > limit * limit ? sqrt(limit * limit / n2) : 1.;
		return (error * scale) * (dt * (weight * gain));
	}

	void updateTilt(uint64_t sample, double dt)
	{
		const double length = _acc.value.norm();
		const double ratio = length / static_cast<double>(CONSTANTS_ONE_G);

		if (!(length > 0.)) {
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
		const double score = _health.update(error, length * 100., dt, 1. / dt);

		if (!PX4_ISFINITE(score)) {
			_restart = true;
			return;
		}

		const matrix::Quatd integral{_q(0), _q(1), _q(2), _q(3)};
		const auto body_change = integral.rotateVectorInverse(_acc_change.value);
		_health.motion(body_change, dt);
		const double weight = _health.weight(score, sample - _epoch);

		if (!(ratio > 0.9 && ratio < 1.1)) {
			return;
		}

		if (weight > 0.) {
			const auto step = tiltStep(error, _limit, _p, weight, dt);
			// Ground diagnostics only. Synchronize the value, not the higher TD4 states.
			const auto increment = biasStep(_alignment, integral, step, _gyro.value, _i, false);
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

		// The initial field score is distinct from the continuous per-source score.
		if (_mag_sample.timestamp_sample) {
			const auto field = _alignment.rotateVector(_mag.value);

			if (!field.isAllFinite() || hypot(field(0), field(1)) <= 1.e-6) {
				_mag_yaw = NAN;

			} else if (!PX4_ISFINITE(_mag_yaw)) {
				// FLU to FRD and ENU to NED: pi/2 - atan2(X, -Y), modulo 2*pi.
				_mag_yaw = atan2(-field(1), field(0));
				_mag_last_angle = 0.;
				_mag_rate_min = -10.;
				_mag_rate_max = 10.;
				_mag_last_strength = 0.6;
				_mag_score = -1000.;
				_heading = {};
				const double strength = field.norm();
				const int health = strength < 0.3 || strength > 0.9 ? -100 : 50;
				PX4_INFO("mag seed %llu %.9g health %d", (unsigned long long)sample, _mag_yaw, health);

			} else {
				const double residual = matrix::wrap_pi(atan2(field(1), field(0)) + _mag_yaw);
				updateMagScore(residual, field.norm(), dt);
				correctMagYaw(residual, dt);
			}
		}

		if (_history && (_dao[0].device || _dao[1].device)) {
			trackDao(dt);
		}

		if (++_steps == 250) {
			_steps = 0;
			const auto q = _alignment * integral;

			if (_history) {
				if (_frames.selection.selected >= kty::HeadingSelection::first_dao && _frames.dao_connected) {
					const auto attitude = _frames.attitude(q);
					PX4_INFO("DAO attitude %llu slot %d %.9g %.9g %.9g %.9g", (unsigned long long)sample,
						 _frames.selection.selected, attitude(0), attitude(1), attitude(2), attitude(3));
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

			if (_mag_sample.timestamp_sample && PX4_ISFINITE(_mag_yaw)) {
				PX4_INFO("mag score %.9g span %.9g", _mag_score, _mag_rate_max - _mag_rate_min);
				PX4_INFO("mag selected %d yaw %.12g offset %.12g", (int)(_heading.selected == 0), _mag_yaw, _heading.offset);
				const auto magnetic = matrix::Quatd{cos(_mag_yaw * 0.5), 0., 0., sin(_mag_yaw * 0.5)} * q;
				PX4_INFO("mag attitude %llu %.9g %.9g %.9g %.9g", (unsigned long long)sample,
					 magnetic(0), magnetic(1), magnetic(2), magnetic(3));
			}

			if (_mag_sample.timestamp_sample) {
				const auto field = _alignment.rotateVector(_mag.value);
				PX4_INFO("mag track %llu %.8g %.8g %.8g", (unsigned long long)_mag_sample.timestamp_sample,
					 field(0), field(1), field(2));
			}

			PX4_INFO("init %u heading pending motion %.8g %.8g", (unsigned)_initialization,
				 _health.width_min, _health.width_max);
			PX4_INFO("pure acc score %.6g weight %.6g latch %d", score, weight, (int)_health.latched);
			PX4_INFO("ground bias %.8g %.8g %.8g change %.8g", _bias(0), _bias(1), _bias(2), _acc_change.value.norm());
			PX4_INFO("tilt track %llu %.7f %.7f %.7f %.7f", (unsigned long long)sample,
				 q(0), q(1), q(2), q(3));
		}
	}

	// MagHealthChks: signed score, not a probability. No source selection or feedback here.
	void updateMagScore(double angle, double strength, double dt)
	{
		const double diff = angle - _mag_last_angle;
		// MAX retains the sign of an exact half turn, unlike the half-open matrix wrap.
		const double delta = diff > M_PI || diff < -M_PI ? matrix::wrap_pi(diff) : diff;
		const double frequency = 1. / dt;
		AccHealth::envelope(0.8 * dt, delta * frequency, _mag_rate_min, _mag_rate_max);
		const double spread = (_mag_rate_max - _mag_rate_min) * (180. / M_PI) * 5.;
		const double change = (strength - _mag_last_strength) * frequency * 20.;
		const double penalty = strength < 0.2 || strength > 1.2 ? 1. : 0.;
		_mag_score = 1. - (penalty + spread * spread + change * change);
		_mag_last_angle = angle;
		_mag_last_strength = strength;
	}

	double _mag_last_angle{}, _mag_last_strength{}, _mag_score{};
	double _mag_rate_min{}, _mag_rate_max{};
	kty::HeadingSelection _heading{};

	void correctMagYaw(double angle, double dt)
	{
		// vehicle_magnetometer supplies one calibrated source. Never populate
		// other slots by duplicating it or substituting a GNSS heading field.
		kty::HeadingSelection::Source sources[kty::HeadingSelection::count]{};
		sources[0] = {_mag_score, angle};
		const double step = _heading.update(sources, dt);

		if (_heading.selected == 0) {
			_mag_yaw = matrix::wrap_pi(_mag_yaw - step);
			_mag_last_angle -= step;
		}
	}

	double _mag_yaw{NAN};
	matrix::Quatd _alignment{};
	uint16_t _steps{};
	float _p{}, _i{}, _limit{};
	matrix::Vector3d _bias{}, _previous_acc{};
	uint64_t _epoch{};
	float _gain{}, _mag_gain{};
	uORB::Subscription _mag_sub{ORB_ID(vehicle_magnetometer)};
	vehicle_magnetometer_s _mag_sample{};
	kty::TrackingDifferentiator _mag{};
	static constexpr uint16_t fast_samples = 3000;
	static constexpr uint16_t tilt_aligned = 20000; // Heading still pending, not MS_Ready.
	uint16_t _initialization{};
	kty::TrackingDifferentiator _acc{}, _gyro{}, _acc_change{};
	perf_counter_t _tracking{perf_alloc(PC_COUNT, "kty: nominal TD4")};
	kty::GyroHistory *_history{};
	uint32_t _last_gyro_dt_us{};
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
