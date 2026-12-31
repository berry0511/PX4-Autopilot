#pragma once

#include <lib/kty/Timing.hpp>
#include "AngleTracker.hpp"
#include "VerticalObserver.hpp"

namespace kty
{
// MAX default vertical position and takeoff branches. ENU cm, s, percent.
class HeightControl
{
public:
	enum class Command : uint8_t { Position, Takeoff, Velocity, Lock, OffboardPosition, OffboardVelocity, Continue };

	struct Input {
		double position{}, velocity{}, acceleration{};
		double goal{}, home{}, minimum{}, idle{}, climb_limit{450.};
		double feed_velocity{}, feed_acceleration{}; // ENU cm/s and cm/s²
		Command command{Command::Position};
		bool velocity_only{};
		bool release_position{}; // explicit end of Navigator's altitude request

		// MAX Position_Control_Takeoff_HeightRelative uses centimetres.
		static bool validTakeoff(double cm) { return std::isfinite(cm) && cm > 0.; }

		bool valid() const
		{
			return command <= Command::Continue && (command != Command::Takeoff || validTakeoff(goal))
			       && (velocity_only ? command == Command::Velocity : (std::isfinite(position) && std::isfinite(home)))
			       && std::isfinite(velocity) && std::isfinite(acceleration)
			       && std::isfinite(feed_velocity) && std::isfinite(feed_acceleration)
			       && std::isfinite(goal)
			       && minimum >= 0. && minimum <= idle && idle <= 100.
			       && climb_limit > 0. && climb_limit <= 500.;
		}
	};

	struct Output {
		Command mode{Command::Position}; // next update
		AngleTracker::Jet trajectory{};
		double velocity{}, acceleration{}, boost{}, error{}, throttle{};
		double diagnostic_jerk{NAN}; // absent on ground/ramp paths
	};

	// Enter height hold in flight without re-running the ground takeoff ramp.
	void capture(double position, double velocity)
	{
		*this = {};
		_seeded = true;
		_goal = position;
		_ref = {position, velocity, 0., 0.};
	}

	// A PX4 datum change moves the tracking state and any stored absolute
	// target. Relative takeoff height and commanded rates do not move.
	void shift(double up, double speed)
	{
		_ref.value += up;
		_ref.first += speed;
		_goal += up;
	}

	bool advance(const Input &in, const VerticalObserver::Estimate &eso, double cosine, bool airborne,
		     double previous, double lag, Output &out, bool known = true)
	{
		out = {};

		if (!in.valid() || !(lag > 0. && std::isfinite(lag)) || !std::isfinite(eso.acceleration)
		    || !std::isfinite(eso.force) || !(eso.gain >= 10. && eso.gain <= 1000.)
		    || !(cosine > 0. && cosine <= 1.) || !(previous >= 0. && previous <= 100.)) {
			return false;
		}

		if ((!_seeded && airborne) || (in.velocity_only && !airborne)) {
			return false;
		}

		switch (in.command) {
		case Command::Takeoff:
			if (airborne) {
				return false;
			}

			_height = in.goal;
			_mode = in.command;
			break;

		case Command::Position:
			_goal = in.goal;
			_mode = in.command;
			break;

		case Command::Velocity:
			_speed = in.goal;
			_mode = in.command;
			break;

		case Command::Lock:
			_ref.value = in.position;

			if (_mode != Command::Position || in.release_position) {
				_mode = Command::Lock;
			}

			break;

		case Command::OffboardPosition:
			_goal = in.goal;
			[[fallthrough]];
		case Command::OffboardVelocity:
			_speed = in.feed_velocity;
			_feed = in.feed_acceleration;
			_mode = in.command;
			break;

		case Command::Continue:
			break;
		}

		const bool takeoff = _mode == Command::Takeoff;
		const bool velocity = _mode == Command::Velocity;
		const bool pva = _mode == Command::OffboardPosition;
		const bool va = _mode == Command::OffboardVelocity;
		const bool track3 = velocity || va || _mode == Command::Lock;
		const bool upward = _feed >= 0. && ((pva && _goal >= in.position + 10. && _speed >= 0.)
						 || (va && _speed >= 10.));

		if (!airborne && !upward) {
			if (!_seeded || _mode == Command::Position || pva || va) {
				_goal = in.position;
			}

			if (takeoff) {
				_goal = in.position + _height;

				if (!std::isfinite(_goal)) {
					return false;
				}
			}

			if (_mode == Command::Lock) {
				_mode = Command::Position;

			} else {
				_ref = {in.position, takeoff || velocity ? 35. : 0., 0., 0.};
			}

			_seeded = true;
			out.mode = _mode;
			out.trajectory = _ref;

			if (takeoff || (velocity && _speed > 0.)) {
				out.throttle = ramp(in.minimum, previous, known);

			} else {
				out.throttle = in.idle;
			}

			return true;
		}

		const double climb = takeoff && in.position - in.home < 100. ? 50. : in.climb_limit;
		const double e = _goal - _ref.value;
		// Pilot velocity is already scaled by MPC_Z_VEL_MAX_UP. Keep the
		// separate offboard feed limit and the existing descent limit.
		const double speed = velocity ? fmax(-400., _speed) : va ? fmax(-400., fmin(500., _speed)) : 0.;
		const double cap = pva ? (e > 0. ? 500. : 400.) : (e > 0. ? 150. : 120.);
		const double command_rate = pva ? _speed : 0.;
		const double command_acc = pva ? _feed : 0.;
		auto v = track3 ? AngleTracker::Jet{speed, va ? _feed : 0.}
			 : AngleTracker::response(1., takeoff ? climb : cap,
						  {e, command_rate - _ref.first, command_acc - _ref.second, -_ref.third});
		v.value += command_rate;
		v.first += command_acc;
		const double ev = v.value - _ref.first;
		const double limit = takeoff ? (ev > 0. ? 250. : 200.) : (ev > 0. ? 800. : 600.);
		const auto a = AngleTracker::response(5., limit, {ev, v.first - _ref.second, v.second - _ref.third, 0.});
		const double ea = a.value + v.first - _ref.second;
		const auto j = AngleTracker::response(50., takeoff ? 800. : (ea > 0. ? 5000. : 3000.),
						      {ea, a.first + v.second - _ref.third, 0., 0.});
		const double snap = 60. * (j.value + a.first + v.second - _ref.third) + j.first + a.second + v.third;
		_ref.value += dt * _ref.first;
		_ref.first += dt * _ref.second;
		_ref.second += dt * _ref.third;
		_ref.third += dt * snap;

		if (!std::isfinite(_ref.value) || !std::isfinite(_ref.first)
		    || !std::isfinite(_ref.second) || !std::isfinite(_ref.third)) {
			return false;
		}

		// Transition only after tracking. The locking tick uses track3 feedback.
		if (_mode == Command::Lock && fabs(in.velocity) <= 10. && fabs(_ref.first) <= .3
		    && fabs(_ref.second) <= .3 && fabs(_ref.third) <= .3) {
			_goal = _ref.value = in.position;
			_mode = Command::Position;

		} else if (takeoff && fabs(_ref.value - _goal) < .7 && fabs(_goal - in.position) < 50.
			   && fabs(_ref.first) <= .7 && fabs(_ref.second) <= .7) {
			_mode = Command::Position;
		}

		out.mode = _mode;
		out.trajectory = _ref;

		// Upward Offboard tracks on the ground before the common launch ramp.
		if (!airborne) {
			_seeded = true;
			out.throttle = ramp(in.minimum, previous, known);
			return true;
		}

		const double dz = track3 ? 0. : _ref.value - in.position;
		const auto pos = track3 ? AngleTracker::Jet{} : AngleTracker::response(1., dz > 0. ? 500. : 350.,
							{dz, _ref.first - in.velocity, _ref.second - eso.acceleration, 0.});
		out.velocity = pos.value + _ref.first;
		const double dv = out.velocity - in.velocity;
		const double feed = pos.first + _ref.second;
		const auto vel = AngleTracker::response(2., dv > 0. ? 250. : 200., {dv, feed - eso.acceleration, 0., 0.});
		out.acceleration = vel.value + feed;
		const double jerk = vel.first + pos.second + _ref.third;
		out.diagnostic_jerk = jerk;

		// Source keeps a signed float timer, clearing on a sign reversal.
		if (dv > 7. && _duration >= 0.f) {
			_duration = static_cast<float>(static_cast<double>(_duration) + dt);

		} else if (dv < -7. && _duration <= 0.f) {
			_duration = static_cast<float>(static_cast<double>(_duration) - dt);

		} else {
			_duration = 0.f;
		}

		out.boost = fmaxf(-500.f, fminf(500.f, 80.f * _duration * _duration * _duration));

		// ZSenseOrder=2 selects TD4_Lite::track3, followed by feedback translation.
		const double residual = out.acceleration + out.boost - in.acceleration - _error;
		const double third = 40. * (40. * (40. * residual - 3. * _rate) - 3. * _second);
		_error += dt * _rate;
		_rate += dt * _second;
		_second += dt * third;
		out.error = _error;
		_error -= dt * (10. * out.error);
		_rate -= 10. * out.error;
		const double demand = fmax(1., eso.force) / eso.gain
				      + lag * (10. * fmax(.3, cosine) * out.error + jerk) / eso.gain;

		if (!std::isfinite(demand) || !std::isfinite(_second) || !std::isfinite(_rate)
		    || !std::isfinite(out.velocity)) {
			return false;
		}

		out.throttle = cosine > .1 ? fmax(0., fmin(100., demand / cosine)) : 50.;
		return true;
	}

private:
	double ramp(double minimum, double previous, bool known)
	{
		_error = _rate = _second = 0.;
		// A missing allocation is not a measured zero. Hold only the
		// current ramp request; never integrate through the outage.
		return known ? fmin(100., fmax(minimum, previous + dt * 20.)) : previous;
	}

	static constexpr double dt = Timing::control_dt;
	AngleTracker::Jet _ref{};
	double _error{}, _rate{}, _second{};
	float _duration{};
	Command _mode{Command::Position};
	double _goal{}, _height{}, _speed{}, _feed{};
	bool _seeded{};
};
}
