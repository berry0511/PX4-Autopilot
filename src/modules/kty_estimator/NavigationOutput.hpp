#pragma once

#include "NavigationErrors.hpp"
#include <uORB/Publication.hpp>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_global_position.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_odometry.h>

namespace kty
{
// SITL transport probe. Native estimator aliases only, no selector or vehicle output.
struct NavigationOutput {
	uORB::Publication<vehicle_attitude_s> attitude{ORB_ID(estimator_attitude)};
	uORB::Publication<vehicle_local_position_s> local{ORB_ID(estimator_local_position)};
	uORB::Publication<vehicle_global_position_s> global{ORB_ID(estimator_global_position)};
	uORB::Publication<vehicle_odometry_s> odometry{ORB_ID(estimator_odometry)};

	vehicle_local_position_s l{};
	vehicle_global_position_s g{};
	vehicle_attitude_s a{};
	vehicle_odometry_s o{};
	uint64_t epoch{}, reference{};
	bool had_xy{}, had_z{}, interrupted{};

	void update(uint64_t now, uint64_t sample, uint64_t session, const matrix::Quatd &q,
		    const InertialPrediction &state, const NavigationErrors &nav, bool heading)
	{
		if (!heading || !q.isAllFinite() || !state.position.isAllFinite() || !state.velocity.isAllFinite()) {
			interrupted = true;
			return;
		}

		const bool restart = interrupted || epoch != session;
		interrupted = false;
		epoch = session;
		bool reset = false;

		if (restart && a.timestamp) {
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

		if (restart || !nav.origin.initialized) {
			reference = 0;
		}

		if (!reference && nav.origin.initialized) {
			reference = sample;
		}

		const bool xy = nav.xy.index >= 0 && reference;
		const bool z = nav.z.index >= 0 && nav.vertical_origin;
		const auto &p = state.position;
		const auto &v = state.velocity;
		const float north = static_cast<float>(p(1) * .01);
		const float east = static_cast<float>(p(0) * .01);
		const float down = static_cast<float>(-p(2) * .01);
		const float vn = static_cast<float>(v(1) * .01);
		const float ve = static_cast<float>(v(0) * .01);
		const float vd = static_cast<float>(-v(2) * .01);

		if (xy && had_xy && (restart || !l.xy_valid)) {
			l.delta_xy[0] = north - l.x;
			l.delta_xy[1] = east - l.y;
			l.delta_vxy[0] = vn - l.vx;
			l.delta_vxy[1] = ve - l.vy;
			++l.xy_reset_counter;
			++l.vxy_reset_counter;
			reset = true;
		}

		if (z && had_z && (restart || !l.z_valid)) {
			l.delta_z = down - l.z;
			l.delta_vz = vd - l.vz;
			++l.z_reset_counter;
			++l.vz_reset_counter;
			reset = true;
		}

		// Keep the last valid local values for reset deltas. Consumers must check flags.
		if (xy) {
			l.x = north;
			l.y = east;
			l.vx = vn;
			l.vy = ve;
		}

		if (z) {
			l.z = down;
			l.vz = vd;
			const float alt = static_cast<float>((nav.altitude + p(2)) * .01);

			if (had_z && (restart || !l.z_valid)) {
				g.delta_alt = alt - g.alt;
			}

			g.alt = alt;
		}

		had_xy |= xy;
		had_z |= z;
		l.xy_valid = l.v_xy_valid = xy;
		l.z_valid = l.v_z_valid = z;
		l.heading = static_cast<float>(matrix::Euler<double>(q).psi());
		l.heading_var = l.tilt_var = l.unaided_heading = NAN;
		l.heading_good_for_control = false;
		l.ax = l.ay = l.az = l.z_deriv = NAN;
		l.dist_bottom = l.dist_bottom_var = NAN;
		l.vxy_max = l.vz_max = l.hagl_min = l.hagl_max_z = l.hagl_max_xy = NAN;
		l.eph = l.epv = l.evh = l.evv = g.eph = g.epv = NAN;
		l.ref_timestamp = reference;
		l.ref_lat = reference ? nav.origin.lat0 * (180. / M_PI) : double(NAN);
		l.ref_lon = reference ? nav.origin.lon0 * (180. / M_PI) : double(NAN);
		l.ref_alt = nav.vertical_origin ? static_cast<float>(nav.altitude * .01) : NAN;

		// Invert PvtInput::Local at the resulting latitude, not the origin latitude.
		const double lat = nav.origin.lat0 + p(1) / 637139300.;
		const double scale = cos(lat);
		l.xy_global = g.lat_lon_valid = xy && fabs(lat) < M_PI * .5 && scale > 1.e-6;
		l.z_global = g.alt_valid = z;
		g.lat = g.lat_lon_valid ? lat * (180. / M_PI) : double(NAN);
		g.lon = g.lat_lon_valid ? matrix::wrap_pi(nav.origin.lon0 + p(0) / (637139300. * scale)) * (180. / M_PI) : double(NAN);
		g.alt_ellipsoid = g.terrain_alt = NAN;
		g.lat_lon_reset_counter = l.xy_reset_counter;
		g.alt_reset_counter = l.z_reset_counter;

		o.pose_frame = vehicle_odometry_s::POSE_FRAME_NED;
		o.velocity_frame = vehicle_odometry_s::VELOCITY_FRAME_NED;
		o.position[0] = xy ? north : NAN;
		o.position[1] = xy ? east : NAN;
		o.position[2] = z ? down : NAN;
		o.velocity[0] = xy ? vn : NAN;
		o.velocity[1] = xy ? ve : NAN;
		o.velocity[2] = z ? vd : NAN;

		for (int i = 0; i < 3; ++i) {
			o.angular_velocity[i] = o.position_variance[i] = o.orientation_variance[i] = o.velocity_variance[i] = NAN;
		}

		if (reset) {
			++o.reset_counter;
		}

		a.timestamp_sample = l.timestamp_sample = g.timestamp_sample = o.timestamp_sample = sample;
		a.timestamp = l.timestamp = g.timestamp = o.timestamp = now;
		attitude.publish(a);
		local.publish(l);
		global.publish(g);
		odometry.publish(o);
	}
};
}
