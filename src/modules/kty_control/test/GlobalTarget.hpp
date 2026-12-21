#pragma once

#include "LocalTarget.hpp"
#include "../../kty_estimator/GlobalSelection.hpp"

namespace kty
{
// Offline message 86. References are supplied independently by the caller, never inferred from a target.
struct GlobalTarget {
	struct Reference {
		PvtInput::Local map{};
		matrix::Vector2<double> horizontal_offset{NAN, NAN}; // optimal XYZ, ENU cm
		double vertical_offset{NAN}; // optimal Z, cm
		double home_z{NAN}; // local cm

		void useGlobal(const GlobalSelection &selection)
		{
			map = selection.xyz_map;
			horizontal_offset = selection.xyz_offset;
			vertical_offset = selection.z_offset;
		}
	};

	using Result = LocalTarget::Result;

	static Result decode(const mavlink_set_position_target_global_int_t &p, const Reference &ref, HeightControl::Input &z,
			     QuadRateLoop::AngleTarget &angles, HorizontalControl::Input &xy, OffboardTimeout::Refresh &refresh)
	{
		refresh = {};
		const auto frame = p.coordinate_frame;
		const bool global = frame == MAV_FRAME_GLOBAL || frame == MAV_FRAME_GLOBAL_INT;
		const bool relative = frame == MAV_FRAME_GLOBAL_RELATIVE_ALT || frame == MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
		const bool terrain = frame == MAV_FRAME_GLOBAL_TERRAIN_ALT || frame == MAV_FRAME_GLOBAL_TERRAIN_ALT_INT;

		if (!global && !relative && !terrain) {
			return Result::Unsupported;
		}

		// Share mask checks and NED feed mapping. Do not round projected coordinates through float.
		mavlink_set_position_target_local_ned_t local{};
		local.coordinate_frame = MAV_FRAME_LOCAL_NED;
		local.type_mask = p.type_mask;
		local.vx = p.vx;
		local.vy = p.vy;
		local.vz = p.vz;
		local.afx = p.afx;
		local.afy = p.afy;
		local.afz = p.afz;
		local.yaw = p.yaw;
		local.yaw_rate = p.yaw_rate;
		auto next_z = z;
		auto next_angles = angles;
		auto next_xy = xy;
		OffboardTimeout::Refresh groups{};
		const auto status = LocalTarget::decode(local, next_z, next_angles, next_xy, groups);

		if (status != Result::Ready) {
			return status;
		}

		if (groups.z && next_z.command == LocalTarget::Z::OffboardPosition) {
			if (terrain) {
				return Result::TerrainConflict;
			}

			const double origin = global ? -ref.vertical_offset : ref.home_z;

			if (!std::isfinite(origin)) {
				return Result::MissingReference;
			}

			next_z.goal = origin + static_cast<double>(p.alt) * 100.;

			if (!std::isfinite(next_z.goal)) {
				return Result::Nonfinite;
			}
		}

		if (groups.xy && next_xy.command == LocalTarget::XY::OffboardPosition) {
			if (p.lat_int < -900000000 || p.lat_int > 900000000 || p.lon_int < -1800000000 || p.lon_int > 1800000000) {
				return Result::InvalidCoordinate;
			}

			auto map = ref.map;

			if (!map.initialized || !(fabs(map.lat0) <= M_PI_2 && fabs(map.lon0) <= M_PI)
			    || !ref.horizontal_offset.isAllFinite()) {
				return Result::MissingReference;
			}

			PvtInput::Result point{};
			point.available = true;
			point.lat = p.lat_int * 1e-7;
			point.lon = p.lon_int * 1e-7;
			map.update(point, 0, 0, true);
			next_xy.goal = matrix::Vector2<double>{map.east, map.north} - ref.horizontal_offset;

			if (!next_xy.goal.isAllFinite()) {
				return Result::Nonfinite;
			}
		}

		z = next_z;
		angles = next_angles;
		xy = next_xy;
		refresh = groups;
		return Result::Ready;
	}
};
}
