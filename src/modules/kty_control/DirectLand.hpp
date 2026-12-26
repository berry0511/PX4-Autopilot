#pragma once

#include "QuadRateLoop.hpp"

namespace kty
{
// MAX ordinary function 1. Guidance only; Commander owns disarming.
class DirectLand
{
public:
	using XY = HorizontalControl;
	using Z = HeightControl;
	using Yaw = AngleTracker::YawCommand;

	enum class Result { Invalid, WaitPosition, Brake, Descend, RequestDisarm };

	struct Input {
		bool enabled{}, xy_hold{}, z_hold{}, airborne{}, automatic{};
		matrix::Vector2<double> xy{};
		double z{}, home{}, range{INFINITY};
	};

	struct Decision {
		Result result{Result::Invalid};
		matrix::Vector2<double> target{};
		double speed{};
		Yaw yaw{Yaw::Continue};

		bool apply(XY::Input &xy, Z::Input &z, QuadRateLoop::AngleTarget &angle) const
		{
			if (result == Result::Brake) {
				xy.command = XY::Command::Lock;
				xy.brake_limit = -1.;
				z.command = Z::Command::Lock;
			} else if (result == Result::Descend) {
				xy.command = XY::Command::OffboardPosition;
				xy.goal = target;
				xy.feed_velocity.zero();
				xy.feed_acceleration.zero();
				z.command = Z::Command::Velocity;
				z.goal = speed;
			} else {
				return false;
			}
			angle.yaw_command = yaw;
			return true;
		}
	};

	// ENU cm/s. MAX PC_maxAutoVelDn and PC_LandVel; bound the offline domain.
	static double velocity(double h, float down = 350.f, float land = 50.f)
	{
		if (!std::isfinite(h) || !(down > 0 && down <= 400 && land > 0 && land <= 400)) {
			return NAN;
		}
		const double cap = down < 100.f ? 100.f : down;
		const double slow = land;

		if (h > 1000. + 2. * cap) {
			return -cap;
		}

		return h > 1000. ? -(slow + (h - 1000.) * (cap - slow) / cap / 2.) : -slow;
	}

	// Fresh mode session. NAV_LAND altitude in metres relative to home; NaN means absent.
	bool enter(bool airborne, bool ready, double altitude_m = NAN)
	{
		*this = {};
		_active = ready && airborne;
		_relative = altitude_m * 100.;

		if (std::isfinite(altitude_m) && !std::isfinite(_relative)) {
			_active = false;
		}
		return _active;
	}

#ifdef KTY_PX4_ALLOCATION
	// Run after the current observer update. Idle must zero torque as well
	// as thrust. If lift was detected on this tick, hold the last allocated
	// wrench for this interval; the next tick enters airborne braking.
	static void resolveRampCancel(QuadRateLoop::Trace &frame)
	{
		if (frame.flight.airborne) {
			frame.request = frame.allocation.realized;
			frame.throttle = frame.allocation.collective;

		} else {
			frame.request.zero();
			frame.throttle = 0.;
		}
	}
#endif

	// Reference replay retains the original internal disarm request.
	Decision step(const Input &in)
	{
		auto d = guide(in);

		if (d.result == Result::Descend && !in.airborne) {
			d.result = Result::RequestDisarm;
			_active = false;
			_descending = false;
		}

		return d;
	}

	// Keep the descent demand through contact and possible bounce. PX4
	// decides landed/disarmed; the height loop handles its own ground idle.
	Decision guide(const Input &in)
	{
		Decision d{};
		if (!_active) {
			return d;
		}
		if (!in.enabled) {
			if (!_descending) {
				_active = false;
			}
			_descending = false;
			d.result = Result::WaitPosition;
			return d;
		}
		if (!in.xy.isAllFinite() || !std::isfinite(in.z) || !(in.range >= 0.)) {
			_active = false;
			return d;
		}
		if (!_descending) {
			if (in.xy_hold && in.z_hold) {
				_ground = std::isfinite(_relative) ? in.home + _relative : 1.e9;
				if (!std::isfinite(_ground)) {
					_active = false;
					return d;
				}
				_target = in.xy;
				_descending = true;
			}
			d.result = Result::Brake;
			return d;
		}
		const double height = in.z - _ground;
		if (!std::isfinite(height)) {
			_active = false;
			return d;
		}
		d.speed = velocity(fmin(in.range, height));
		d.target = _target;
		d.yaw = in.automatic ? Yaw::Continue : Yaw::Lock;
		d.result = Result::Descend;
		return d;
	}

	void shiftGround(double up)
	{
		if (_descending && std::isfinite(_relative)) { _ground += up; }
	}

	bool descending() const { return _active && _descending; }

private:
	bool _active{}, _descending{};
	matrix::Vector2<double> _target{};
	double _relative{}, _ground{};
};
} // namespace kty
