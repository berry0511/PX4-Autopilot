#pragma once

#include "../OffboardTimeout.hpp"
#include <common/mavlink.h>

namespace kty
{
// Offline message 84 after routing. Keep raw masks: trajectory_setpoint has already discarded ignored fields.
struct LocalTarget {
	using Z = HeightControl::Command;
	using XY = HorizontalControl::Command;
	using Yaw = AngleTracker::YawCommand;

	enum class Result { Ready, Unsupported, Force, MaskConflict, Nonfinite, MissingReference, InvalidCoordinate, TerrainConflict };

	static Result decode(const mavlink_set_position_target_local_ned_t &p, HeightControl::Input &z,
			     QuadRateLoop::AngleTarget &angles, HorizontalControl::Input &xy, OffboardTimeout::Refresh &refresh)
	{
		refresh = {};
		const bool ned = p.coordinate_frame == MAV_FRAME_LOCAL_NED;

		if (!ned && p.coordinate_frame != MAV_FRAME_LOCAL_ENU) {
			return Result::Unsupported;
		}

		const auto mask = p.type_mask;
		const auto use = [mask](unsigned bits) { return (mask & bits) == 0; };

		if (!use(POSITION_TARGET_TYPEMASK_FORCE_SET)) {
			return Result::Force;
		}

		const bool pos = use(POSITION_TARGET_TYPEMASK_X_IGNORE | POSITION_TARGET_TYPEMASK_Y_IGNORE);
		const bool vel = use(POSITION_TARGET_TYPEMASK_VX_IGNORE | POSITION_TARGET_TYPEMASK_VY_IGNORE);
		const bool acc = use(POSITION_TARGET_TYPEMASK_AX_IGNORE | POSITION_TARGET_TYPEMASK_AY_IGNORE);
		const bool altitude = use(POSITION_TARGET_TYPEMASK_Z_IGNORE);
		const bool climb = use(POSITION_TARGET_TYPEMASK_VZ_IGNORE);
		const bool yaw = use(POSITION_TARGET_TYPEMASK_YAW_IGNORE);
		const bool rate = use(POSITION_TARGET_TYPEMASK_YAW_RATE_IGNORE);

		// MAX reads afy outside the paired acceleration guard. Quarantine the entire ambiguous event.
		if (vel && !use(POSITION_TARGET_TYPEMASK_AY_IGNORE) && (!std::isfinite(p.afy) || fabsf(p.afy) > 0.f)) {
			return Result::MaskConflict;
		}

		const auto enu = [ned](double x, double y) {
			return matrix::Vector2<double>{ned ? y : x, ned ? x : y} * 100.;
		};
		const auto goal = pos ? enu(p.x, p.y) : matrix::Vector2<double>{};
		const auto speed = vel ? enu(p.vx, p.vy) : matrix::Vector2<double>{};
		const auto feed = vel ? enu(acc ? p.afx : 0.f, p.afy) : matrix::Vector2<double>{};
		const double scale = ned ? -100. : 100.;
		const double height = altitude ? scale * static_cast<double>(p.z) : 0.;
		const double vz = climb ? scale * static_cast<double>(p.vz) : 0.;
		const double az = climb && use(POSITION_TARGET_TYPEMASK_AZ_IGNORE) ? scale * static_cast<double>(p.afz) : 0.;
		const double omega = rate ? -static_cast<double>(p.yaw_rate) : 0.;
		const double heading = yaw ? M_PI_2 - static_cast<double>(p.yaw) : omega;

		if (!goal.isAllFinite() || !speed.isAllFinite() || !feed.isAllFinite() || !std::isfinite(height)
		    || !std::isfinite(vz) || !std::isfinite(az) || !std::isfinite(heading) || !std::isfinite(omega)) {
			return Result::Nonfinite;
		}

		// Overlay on prior timeout decisions. Caller supplies measured and aligned headings.
		refresh = {altitude || climb, yaw || rate, pos || vel};

		if (refresh.z) {
			z.command = altitude ? Z::OffboardPosition : Z::OffboardVelocity;
			z.goal = height;
			z.feed_velocity = vz;
			z.feed_acceleration = az;
		}

		if (refresh.yaw) {
			angles.yaw_command = yaw ? Yaw::Offboard : Yaw::Rate;
			angles.angles(2) = heading;
			angles.yaw_reference.rate = omega;
		}

		if (refresh.xy) {
			xy.command = pos ? XY::OffboardPosition : XY::OffboardVelocity;
			xy.goal = goal;
			xy.feed_velocity = speed;
			xy.feed_acceleration = feed;
		}

		return Result::Ready;
	}
};
}
