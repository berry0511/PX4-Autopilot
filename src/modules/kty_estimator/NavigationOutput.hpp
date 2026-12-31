#pragma once

#include <lib/kty/Timing.hpp>
#include "NavigationErrors.hpp"
#include <uORB/Publication.hpp>
#include <uORB/topics/kty_control_history.h>
#include <uORB/topics/kty_attitude_loss.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_odometry.h>

namespace kty
{
// Single KTY solution. No selector, competing estimator or feedback from vehicle topics.
struct NavigationOutput {
	explicit NavigationOutput(bool vehicle = false) : vehicle_enabled(vehicle)
	{
		if (vehicle) {
			history.advertise();
			loss.advertise();
		}
	}

	static bool validAttitude(const matrix::Quatd &q)
	{
		return q.isAllFinite() && fabs(q.norm_squared() - 1.) <= 1.e-6;
	}

	void interruptAttitude()
	{
		attitude_interrupted = true;
		last_heading_aid = 0;
	}

	// A historical tuple never identifies the public solution. Send the
	// withdrawal once, before starting another alignment, not on a local aid loss.
	void withdrawAttitude(uint64_t now)
	{
		interruptAttitude();

		if (!last_public) { return; }

		if (pending_loss.timestamp_sample != last_public) {
			pending_loss = {};
			pending_loss.timestamp_sample = last_public;
		}

		// As before, a retry uses the current publication time. Keep the
		// original diagnostic cause until success or a new public attitude.
		pending_loss.timestamp = now;

		if (loss.publish(pending_loss)) {
			last_public = 0;
			pending_loss = {};
		}
	}

	const bool vehicle_enabled;
	uint64_t last_public{};
	kty_attitude_loss_s pending_loss{};
	uint64_t published_epoch{}; // Only the public attitude sink confirms a completed start.
	uORB::Publication<kty_attitude_loss_s> loss{ORB_ID(kty_attitude_loss)};
	uORB::Publication<kty_control_history_s> history{ORB_ID(kty_control_history)};
	uORB::Publication<vehicle_attitude_s> vehicle_attitude{ORB_ID(vehicle_attitude)};
	uORB::Publication<vehicle_local_position_s> vehicle_local{ORB_ID(vehicle_local_position)};
	uORB::Publication<vehicle_global_position_s> vehicle_global{ORB_ID(vehicle_global_position)};
	uORB::Publication<vehicle_odometry_s> vehicle_odometry{ORB_ID(vehicle_odometry)};

	uORB::Publication<vehicle_attitude_s> attitude{ORB_ID(estimator_attitude)};
	uORB::Publication<vehicle_local_position_s> local{ORB_ID(estimator_local_position)};
	uORB::Publication<vehicle_global_position_s> global{ORB_ID(estimator_global_position)};
	uORB::Publication<vehicle_odometry_s> odometry{ORB_ID(estimator_odometry)};

	vehicle_local_position_s l{};
	vehicle_global_position_s g{};
	vehicle_attitude_s a{};
	vehicle_odometry_s o{};
	uint64_t epoch{}, reference{};
	double reference_lat_rad{}, reference_lon_rad{};
	uint64_t impact_sample{}, impact_cut{};
	uint64_t clip_gyro_start{}, clip_accel_start{};
	bool heading_aided{};
	bool had_xy{}, had_z{}, had_vxy{}, had_vz{};
	bool navigation_interrupted{}, attitude_interrupted{};

	// Timestamp of the actual aiding measurement, not the scan that
	// consumed it. A cached report cannot extend propagation indefinitely.
	uint64_t last_heading_aid{};

	static bool currentAid(uint64_t sample, uint64_t now, uint64_t mag, float health)
	{
		return mag && mag <= sample && sample <= now && now - mag <= 250000
		       && std::isfinite(health) && health > 0.f;
	}

	// The existing propagation horizon bounds earth-referenced navigation,
	// not body rates, tilt or vertical control. It is not a MAX gain.
	static bool horizontalReference(uint64_t sample, uint64_t last_aid, float health)
	{
		return last_aid && last_aid <= sample && sample - last_aid <= 15000000ULL
		       && std::isfinite(health) && health > 0.f;
	}

	// Receiver accuracy plus disagreement, not a covariance. Board inputs
	// include measured lever arm motion, not synthetic GPS accuracy.
	matrix::Vector3d gps_offset{}, gps_velocity{};
	uint64_t gps_epoch{};
	bool relative_height{}, had_msl{};
	float last_msl{};
	float gps_eph{NAN}, gps_speed_accuracy{NAN};
	const PvtInput *gps{};

	// MS_Position restarts the horizontal prediction at zero. That is
	// not the PX4 map origin. Translate only the output frame, never the
	// observer history, and keep the datum across outages in one binding.
	int32_t map_device{};
	uint64_t map_epoch{};
	matrix::Vector2<double> translation{}, pending_translation{};
	uint64_t pending_fix{}, pending_start{};
	float pending_accuracy{};

	bool currentFix(uint64_t now, uint64_t sample) const
	{
		return gps && gps->device > 0 && gps_epoch && gps->epoch == gps_epoch && !gps->closed
		       && gps->result.available && gps->receipt && gps->receipt == gps->state.last
		       && gps->fresh(now)
		       && sample <= now && now - sample <= 250000
		       && gps_eph > 0.f && gps_speed_accuracy > 0.f
		       && std::isfinite(gps_eph) && std::isfinite(gps_speed_accuracy);
	}

	// One translation per reacquisition. No blending of navigation
	// histories, no changes to the estimated velocity or vertical state.
	static bool translate(matrix::Vector3d &p, matrix::Vector2<double> &offset,
			      const matrix::Vector2<double> &fix, const matrix::Vector2<double> &velocity,
			      double delay, bool align)
	{
		if (!fix.isAllFinite() || !velocity.isAllFinite() || !p.isAllFinite()) { return false; }

		if (align) {
			if (!std::isfinite(delay) || delay < 0.) { return false; }

			const auto next = fix + velocity * delay - matrix::Vector2<double>{p(0), p(1)};

			if (!next.isAllFinite()) { return false; }

			offset = next;
		}

		p(0) += offset(0);
		p(1) += offset(1);
		return p.isAllFinite();
	}

	bool alignHorizontal(uint64_t sample, const PvtInput::Local &origin, matrix::Vector3d &p,
			     const matrix::Vector3d &v, bool align, const NavigationErrors &nav)
	{
		auto fix = origin;
		fix.lat0 = reference_lat_rad;
		fix.lon0 = reference_lon_rad;
		const auto &r = gps->result;
		fix.update(r, 0, 0, true);
		const double dt = (double(sample) - double(gps->receipt)) * 1.e-6;
		const matrix::Vector2<double> speed{r.east - gps_velocity(0), r.north - gps_velocity(1)};
		const matrix::Vector2<double> pos{fix.east - gps_offset(0), fix.north - gps_offset(1)};
		const auto point = pos + speed * dt;

		// Match the receiver delay of the position gate, not the attitude
		// tracker's half-interval. Keep the receipt-time accuracy residual.
		double alignment_error = 0.;

		// A single resumed fix cannot validate its own translation.
		// Compare two independent solutions in the same predicted frame
		// before exposing a reset. Re-reading the same receipt never counts.
		if (align) {
			// MAX seeds velocity before applying its horizontal position
			// correction. Do not freeze a translation during that transient.
			const double gain = nav.gains.xy_s;
			const double remaining = .01 * hypot(nav.accumulated(0), nav.accumulated(1));

			if (!(gain > 0. && remaining <= double(gps_eph))) {
				pending_start = pending_fix = 0;
				return false;
			}

			if (pending_fix == gps->receipt) { return false; }

			auto candidate = p;
			matrix::Vector2<double> offset{};

			if (!translate(candidate, offset, point, speed, gps->delay, true)) { return false; }

			const double span = (double(gps->receipt) - double(pending_fix)) * 1.e-6;
			const double bound = double(pending_accuracy) + double(gps_eph) + double(gps_speed_accuracy) * span;
			const double change = (offset - pending_translation).norm() * .01;

			if (!pending_fix || gps->receipt < pending_fix || !(change <= bound)) {
				pending_start = gps->receipt;
			}

			// Keep the remaining XY error within the receiver's position
			// uncertainty for two nominal XY time constants. Do not use
			// velocity precision as a tolerance on position. The pair
			// and the current fix must still meet the age limit.
			const double elapsed = double(gps->receipt - pending_start) * 1.e-6;

			if (span > .25 || !(elapsed * gain >= 2.)) {
				pending_translation = offset;
				pending_accuracy = gps_eph;
				pending_fix = gps->receipt;
				return false;
			}

			translation = offset;
			alignment_error = change;
		}

		pending_start = pending_fix = 0;
		if (!translate(p, translation, point, speed, gps->delay, false)) { return false; }

		const double dn = (point(1) - p(1)) * .01;
		const double de = (point(0) - p(0)) * .01;
		const double dv = hypot(speed(1) - v(1), speed(0) - v(0)) * .01;
		l.evh = static_cast<float>(double(gps_speed_accuracy) + dv);
		l.eph = g.eph = static_cast<float>(double(gps_eph) + alignment_error + fabs(dt) * double(gps_speed_accuracy) + hypot(dn, de));
		return true;
	}

	// PX4 can pair a pending global report with a newer local report.
	// GLOBAL_POSITION_INT converts velocity to signed cm/s without checking
	// validity. Keep the invalid flags and provide finite placeholders only
	// on the public copy. Never substitute them in state, history or deltas.
	static bool prepareVehiclePosition(vehicle_local_position_s &current, const vehicle_global_position_s &global_pos)
	{
		const auto representable = [](float speed) {
			const float cms = speed * 100.f;
			// Float-to-integer conversion truncates toward zero. In
			// particular 327.67f * 100.f can be slightly above 32767.
			return cms > -32769.f && cms < 32768.f;
		};

		if (!current.xy_valid) { current.x = current.y = NAN; }
		if (!current.z_valid) { current.z = NAN; }

		if (!current.v_xy_valid || !representable(current.vx) || !representable(current.vy)) {
			current.v_xy_valid = false;
			current.evh = NAN;
			current.vx = current.vy = 0.f;
		}

		if (!current.v_z_valid || !representable(current.vz)) {
			current.v_z_valid = false;
			current.evv = NAN;
			current.vz = 0.f;
		}

		if (!std::isfinite(current.heading)) {
			current.heading = 0.f;
			current.heading_good_for_control = false;
			return false;
		}

		// Velocity validity belongs to the local report. A bad velocity
		// does not invalidate an independently referenced position.
		return global_pos.lat_lon_valid && global_pos.alt_valid
		       && std::isfinite(global_pos.lat) && std::isfinite(global_pos.lon) && std::isfinite(global_pos.alt);
	}

	void update(uint64_t now, uint64_t sample, uint64_t session, const matrix::Quatd &q,
		    const InertialPrediction &state, const NavigationErrors &nav, uint64_t mag, float health,
		    const vehicle_imu_s *paired = nullptr, bool historical = false, uint64_t accel_end = 0, double motion_enu = 0.)
	{
		// Prediction and attitude have distinct reset domains. Never extend
		// the age of an aiding observation across a navigation outage.
		const bool attitude_valid = validAttitude(q);

		if (epoch != session || !attitude_valid) {
			attitude_interrupted = true;
		}

		if (attitude_interrupted || sample < last_heading_aid
		    || (navigation_interrupted && !horizontalReference(sample, last_heading_aid, health))) {
			last_heading_aid = 0;
		}

		heading_aided = currentAid(sample, now, mag, health) && mag >= session && mag >= last_heading_aid && !historical;

		if (heading_aided) {
			last_heading_aid = mag;
		}

		const bool referenced = horizontalReference(sample, last_heading_aid, health);

		if (!last_heading_aid || (!vehicle_enabled && !referenced)
		    || !attitude_valid
		    || !state.position.isAllFinite() || !state.velocity.isAllFinite()) {
			navigation_interrupted = true;
			return;
		}

		const bool attitude_restart = attitude_interrupted;
		const bool restart = navigation_interrupted || attitude_restart;
		attitude_interrupted = navigation_interrupted = false;
		epoch = session;
		bool reset = false;

		if (attitude_restart && a.timestamp) {
			const matrix::Quatd prior{a.q[0], a.q[1], a.q[2], a.q[3]};
			const auto delta = q * prior.inversed();

			for (int i = 0; i < 4; ++i) {
				a.delta_q_reset[i] = static_cast<float>(delta(i));
			}

			++a.quat_reset_counter;
			l.delta_heading = static_cast<float>(matrix::wrap_pi(matrix::Euler<double>(q).psi() - matrix::Euler<double>(prior).psi()));
			++l.heading_reset_counter;
			reset = true;

		} else if (!a.timestamp) {
			a.delta_q_reset[0] = 1.f;
		}

		for (int i = 0; i < 4; ++i) {
			o.q[i] = a.q[i] = static_cast<float>(q(i));
		}

		const bool selected = nav.xy.index >= 0 && nav.origin.initialized;
		const bool usable = selected && (!vehicle_enabled || currentFix(now, sample));
		const bool new_binding = vehicle_enabled && usable && (map_device != gps->device || map_epoch != gps_epoch);
		const bool changed_origin = reference && (new_binding || (!vehicle_enabled && nav.origin.initialized
					    && (fabs(reference_lat_rad - nav.origin.lat0) > 0.
						|| fabs(reference_lon_rad - nav.origin.lon0) > 0.)));

		if (changed_origin || (!vehicle_enabled && (restart || !nav.origin.initialized))) {
			reference = 0;
		}

		if (!reference && (vehicle_enabled ? usable : nav.origin.initialized)) {
			reference = sample;
			reference_lat_rad = nav.origin.lat0;
			reference_lon_rad = nav.origin.lon0;

			if (vehicle_enabled) {
				map_device = gps->device;
				map_epoch = gps_epoch;
			}
		}

		l.eph = l.epv = l.evh = l.evv = g.eph = g.epv = NAN;
		auto p = state.position;
		bool horizontal = referenced && usable && reference;

		if (!horizontal || restart || changed_origin) { pending_start = pending_fix = 0; }

		if (horizontal && vehicle_enabled) {
			const bool align = had_xy && (restart || changed_origin || !l.xy_valid);
			horizontal = !(historical && align) && alignHorizontal(sample, nav.origin, p, state.velocity, align, nav);
		}

		const bool vertical = nav.z.index >= 0 && (relative_height || nav.vertical_origin);
		const bool xy = horizontal && nav.gains.xy_s > 0.f;
		const bool z = vertical && nav.gains.z_s > 0.f;
		const bool vxy = horizontal && nav.gains.xy_v > 0.f;
		const bool vz = vertical && nav.gains.z_v > 0.f;
		const auto &v = state.velocity;
		const float north = static_cast<float>(p(1) * .01);
		const float east = static_cast<float>(p(0) * .01);
		const float down = static_cast<float>(-p(2) * .01);
		const float vn = static_cast<float>(v(1) * .01);
		const float ve = static_cast<float>(v(0) * .01);
		const float vd = static_cast<float>(-v(2) * .01);
		const bool repaired = impact_sample && sample == impact_sample;

		// Derivatives of corrected outputs, never across an epoch or validity gap.
		l.ax = l.ay = l.az = l.z_deriv = NAN;

		if (!restart && l.timestamp_sample && sample > l.timestamp_sample) {
			const float hz = 1.e6f / static_cast<float>(sample - l.timestamp_sample);

			if (vxy && l.v_xy_valid) {
				l.ax = (vn - l.vx) * hz;
				l.ay = (ve - l.vy) * hz;
			}

			if (vz && l.v_z_valid && !repaired) {
				l.az = (vd - l.vz) * hz;
			}

			if (z && l.z_valid) {
				l.z_deriv = (down - l.z) * hz;
			}
		}

		if (xy && had_xy && (restart || changed_origin || !l.xy_valid)) {
			l.delta_xy[0] = north - l.x;
			l.delta_xy[1] = east - l.y;
			++l.xy_reset_counter;
			reset = true;
		}

		if (vxy && had_vxy && (restart || changed_origin || !l.v_xy_valid)) {
			l.delta_vxy[0] = vn - l.vx;
			l.delta_vxy[1] = ve - l.vy;
			++l.vxy_reset_counter;
			reset = true;
		}

		if (z && had_z && (restart || !l.z_valid)) {
			l.delta_z = down - l.z;
			++l.z_reset_counter;
			reset = true;
		}

		if (vz && had_vz && (restart || repaired || !l.v_z_valid)) {
			if (!repaired) { impact_sample = impact_cut = 0; }
			l.delta_vz = vd - l.vz;
			++l.vz_reset_counter;
			reset = true;
		}

		// Keep the last valid local values for reset deltas. Consumers must check flags.
		if (xy) {
			l.x = north;
			l.y = east;
		}

		if (vxy) {
			l.vx = vn;
			l.vy = ve;
		}

		if (z) {
			l.z = down;
		}

		if (vz) {
			l.vz = vd;
		}

		if (z && nav.vertical_origin) {
			const float alt = static_cast<float>((nav.altitude + p(2)) * .01);

			if (had_msl && (restart || !g.alt_valid)) {
				g.delta_alt = alt - last_msl;
				++g.alt_reset_counter;
			}

			had_msl = true;
			last_msl = g.alt = alt;
		}

		had_xy |= xy;
		had_z |= z;
		had_vxy |= vxy;
		had_vz |= vz;
		l.xy_valid = xy;
		l.v_xy_valid = vxy;
		l.z_valid = z;
		l.v_z_valid = vz;
		l.heading = static_cast<float>(matrix::Euler<double>(q).psi());
		l.heading_var = l.tilt_var = l.unaided_heading = NAN;
		l.heading_good_for_control = vehicle_enabled && heading_aided;
		l.dist_bottom = l.dist_bottom_var = NAN;
		l.vxy_max = l.vz_max = l.hagl_min = l.hagl_max_z = l.hagl_max_xy = NAN;
		if (!xy) { l.eph = g.eph = NAN; }
		if (!vxy) { l.evh = NAN; }
		l.ref_timestamp = reference;
		l.ref_lat = reference ? reference_lat_rad * (180. / M_PI) : double(NAN);
		l.ref_lon = reference ? reference_lon_rad * (180. / M_PI) : double(NAN);
		l.ref_alt = nav.vertical_origin ? static_cast<float>(nav.altitude * .01) : NAN;

		// Invert PvtInput::Local at the resulting latitude, not the origin latitude.
		const double lat = reference_lat_rad + p(1) / 637139300.;
		const double scale = cos(lat);
		l.xy_global = g.lat_lon_valid = xy && fabs(lat) < M_PI * .5 && scale > 1.e-6;
		l.z_global = g.alt_valid = z && nav.vertical_origin;
		if (!g.alt_valid) { g.alt = NAN; }
		g.lat = g.lat_lon_valid ? lat * (180. / M_PI) : double(NAN);
		g.lon = g.lat_lon_valid ? matrix::wrap_pi(reference_lon_rad + p(0) / (637139300. * scale)) * (180. / M_PI) : double(NAN);
		g.alt_ellipsoid = g.terrain_alt = NAN;
		g.lat_lon_reset_counter = l.xy_reset_counter;

		o.pose_frame = vehicle_odometry_s::POSE_FRAME_NED;
		o.velocity_frame = vehicle_odometry_s::VELOCITY_FRAME_NED;
		o.position[0] = xy ? north : NAN;
		o.position[1] = xy ? east : NAN;
		o.position[2] = z ? down : NAN;
		o.velocity[0] = vxy ? vn : NAN;
		o.velocity[1] = vxy ? ve : NAN;
		o.velocity[2] = vz ? vd : NAN;

		for (int i = 0; i < 3; ++i) {
			o.angular_velocity[i] = o.position_variance[i] = o.orientation_variance[i] = o.velocity_variance[i] = NAN;
		}

		if (reset) {
			++o.reset_counter;
		}

		a.timestamp_sample = l.timestamp_sample = g.timestamp_sample = o.timestamp_sample = sample;
		a.timestamp = l.timestamp = g.timestamp = o.timestamp = now;
		// A delayed control callback can miss even a normally published frame.
		// Cache the exact tuple before waking it; never reconstruct IMU from a later read.
		if (vehicle_enabled && paired && paired->timestamp_sample == sample && now >= sample && now - sample <= Timing::pair_age_us) {
			kty_control_history_s packet{};
			packet.timestamp = now;
			packet.imu = *paired;
			packet.epoch = session;
			// A queue drain may skip the repair frame. Keep the reason with
			// this reset only, never through another reset or a session change.
			packet.impact_cut = impact_sample >= session && impact_cut >= session && sample >= impact_sample
					    && sample - impact_sample <= Timing::progress_limit_us ? impact_cut : 0;
			packet.clip_gyro_start = clip_gyro_start;
			packet.clip_accel_start = clip_accel_start;
			clip_gyro_start = clip_accel_start = 0;
			// Boxcar means over the actual calibrated PX4 integration windows.
			// Project once with the attitude in this very snapshot, not a later read.
			const auto &imu = *paired;
			if (!imu.delta_angle_dt || !imu.delta_velocity_dt) { return; }
			for (int i = 0; i < 3; ++i) {
				packet.rate_frd[i] = imu.delta_angle[i] * (1.e6f / imu.delta_angle_dt);
			}
			const matrix::Vector3d dv{imu.delta_velocity[0], imu.delta_velocity[1], imu.delta_velocity[2]};
			packet.up_acceleration = float(-q.rotateVector(dv)(2) * (1.e6 / imu.delta_velocity_dt) - 9.80665);
			packet.accel_end = accel_end;
			packet.historical = historical;
			packet.motion_enu_rad = float(motion_enu);
			packet.attitude = a;
			packet.local = l;
			history.publish(packet);
		}

		if (historical) {
			// Never forward a catch-up sample to public navigation or the live control callback.
			return;
		}

		attitude.publish(a);
		local.publish(l);
		global.publish(g);
		odometry.publish(o);

		// Mirror the exact epoch, timestamps, reset counters and uncertainty semantics.
		// Commander still evaluates the actual navigation report.
		if (vehicle_enabled) {
			if (vehicle_attitude.publish(a)) {
				last_public = sample;
				published_epoch = session;
			}

			auto current = l;
			const bool publish_global = prepareVehiclePosition(current, g);

			if (vehicle_local.publish(current) && publish_global) {
				vehicle_global.publish(g);
			}

			vehicle_odometry.publish(o);
		}
	}
};
}
