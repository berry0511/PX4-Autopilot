#pragma once

#include "../kty_estimator/GlobalSelection.hpp"
#include <float.h>
#include <matrix/math.hpp>

namespace kty
{
// Offline MAX Home state. Called at the throttle update, not at an airborne transition.
class HomeReference
{
public:
	using V = matrix::Vector2<double>;
	static constexpr unsigned count = 16;

	struct Sensor {
		bool available{};
		unsigned type{}, data{};
		double z{}, trust{};

		bool usable() const
		{
			const unsigned group = data & ~16U;
			return available && type <= 1 && (group == 1 || group == 2 || group == 101 || group == 102)
			       && std::isfinite(z) && trust >= 0. && trust <= static_cast<double>(FLT_MAX);
		}
	};

	struct Input {
		bool enabled{}, ready{}, healthy_xy{}, global_xy{};
		double local_z{NAN}, yaw{NAN};
		V healthy_position{}, global_position{}, offset{};
		PvtInput::Local map{};

		void useGlobal(const GlobalSelection &selection, const V &position)
		{
			global_xy = selection.xy.index >= 0;
			global_position = position;
			map = selection.xy_map;
			offset = selection.xy_offset;
		}
	};

	struct Snapshot {
		double z{NAN}, yaw{NAN};
		V point{}, lat_lon{};
		bool local_valid{}, global_stored{}, global_updated{};
	};

	struct Relative {
		int slot{-1};
		double height{NAN};
	};

	const Snapshot &update(const Input &in, const Sensor (&sensors)[count])
	{
		_home.global_updated = false;

		if (in.enabled) {
			_home.local_valid &= in.ready;
			return _home;
		}

		_home.z = std::isfinite(in.local_z) ? in.local_z : static_cast<double>(NAN);
		_home.yaw = std::isfinite(in.yaw) ? in.yaw : static_cast<double>(NAN);
		_home.local_valid = in.healthy_xy && in.healthy_position.isAllFinite();

		if (_home.local_valid) {
			_home.point = in.healthy_position;
		}

		if (in.global_xy && reproject(in, _home.lat_lon)) {
			_home.global_stored = _home.global_updated = true;
		}

		const auto &s = sensors[_scan];
		_saved[_scan] = s.usable() ? Baseline{static_cast<float>(s.trust), s.z} : Baseline{};
		_scan = (_scan + 1) % count;
		return _home;
	}

	Relative relative(const Sensor (&sensors)[count]) const
	{
		Relative out{};
		float best = -1.f;

		for (unsigned i = 0; i < count; ++i) {
			const auto &s = sensors[i];
			const auto &base = _saved[i];

			if (base.trust < 0.f || !s.usable()) {
				continue;
			}

			const float trust = fminf(base.trust, static_cast<float>(s.trust));

			if (best < 0.f || trust < best) {
				best = trust;
				out = {static_cast<int>(i), s.z - base.z};
			}
		}

		return std::isfinite(out.height) ? out : Relative{};
	}

private:
	struct Baseline {
		float trust{-1.f};
		double z{};
	};

	static bool reproject(const Input &in, V &result)
	{
		if (!in.map.initialized || !(fabs(in.map.lat0) <= M_PI_2 && fabs(in.map.lon0) <= M_PI)) {
			return false;
		}

		const V p = in.global_position + in.offset;
		const double lat = in.map.lat0 + p(1) / 637139300.;

		if (!(fabs(lat) <= M_PI_2) || fabs(cos(lat)) < DBL_EPSILON) {
			return false;
		}

		double lon = in.map.lon0 + p(0) / 637139300. / cos(lat);

		if (!std::isfinite(lon)) {
			return false;
		}

		lon = fmod(lon, 2. * M_PI);

		if (fabs(lon) > M_PI) {
			lon -= copysign(2. * M_PI, lon);
		}

		result = V{lat, lon} * (180. / M_PI);
		return true;
	}

	Snapshot _home{};
	Baseline _saved[count]{};
	unsigned _scan{};
};
}
