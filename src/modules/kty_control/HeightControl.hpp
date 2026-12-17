#pragma once

#include "AngleTracker.hpp"
#include "VerticalObserver.hpp"

namespace kty
{
// MAX default vertical position and takeoff branches. ENU cm, s, percent.
class HeightControl
{
public:
	enum class Command : uint8_t { Position, Takeoff, Velocity, Lock, Continue };

	struct Input {
		double position{}, velocity{}, acceleration{};
		double goal{}, home{}, minimum{}, idle{}, climb_limit{450.};
		Command command{Command::Position};

		bool valid() const
		{
			return command <= Command::Continue && (command != Command::Takeoff || goal >= 10.)
			       && std::isfinite(position) && std::isfinite(velocity) && std::isfinite(acceleration)
			       && std::isfinite(goal) && std::isfinite(home)
			       && minimum >= 0. && minimum <= idle && idle <= 100.
			       && climb_limit > 0. && climb_limit <= 500.;
		}
	};

	struct Output {
		Command mode{Command::Position}; // next update
		AngleTracker::Jet trajectory{};
		double velocity{}, acceleration{}, boost{}, error{}, throttle{};
	};

	bool advance(const Input &in, const VerticalObserver::Estimate &eso, double cosine, bool airborne,
		     double previous, Output &out)
	{
		out = {};

		if (!in.valid() || !std::isfinite(eso.acceleration)
		    || !std::isfinite(eso.force) || !(eso.gain >= 10. && eso.gain <= 1000.)
		    || !(cosine > 0. && cosine <= 1.) || !(previous >= 0. && previous <= 100.)) {
			return false;
		}

		if (!_seeded && airborne) {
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

			if (_mode != Command::Position) {
				_mode = Command::Lock;
			}

			break;

		case Command::Continue:
			break;
		}

		const bool takeoff = _mode == Command::Takeoff;
		const bool velocity = _mode == Command::Velocity;
		const bool track3 = velocity || _mode == Command::Lock;

		if (!airborne) {
			if (!_seeded || _mode == Command::Position) {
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
				_error = _rate = _second = 0.;
				out.throttle = fmin(100., fmax(in.minimum, previous + dt * 20.));

			} else {
				out.throttle = in.idle;
			}

			return true;
		}

		const double climb = in.position - in.home < 100. ? 50. : in.climb_limit;
		const double e = _goal - _ref.value;
		const double speed = velocity ? fmax(-400., fmin(500., _speed)) : 0.;
		const auto v = track3 ? AngleTracker::Jet{speed}
			       : AngleTracker::response(1., takeoff ? climb : (e > 0. ? 150. : 120.),
					       {e, -_ref.first, -_ref.second, -_ref.third});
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

		const double dz = _ref.value - in.position;
		const auto pos = track3 ? AngleTracker::Jet{} : AngleTracker::response(1., dz > 0. ? 500. : 350.,
							{dz, _ref.first - in.velocity, _ref.second - eso.acceleration, 0.});
		out.velocity = pos.value + _ref.first;
		const double dv = out.velocity - in.velocity;
		const double feed = pos.first + _ref.second;
		const auto vel = AngleTracker::response(2., dv > 0. ? 250. : 200., {dv, feed - eso.acceleration, 0., 0.});
		out.acceleration = vel.value + feed;
		const double jerk = vel.first + pos.second + _ref.third;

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
				      + static_cast<double>(.07f) * (10. * fmax(.3, cosine) * out.error + jerk) / eso.gain;

		if (!std::isfinite(demand) || !std::isfinite(_second) || !std::isfinite(_rate)
		    || !std::isfinite(_ref.value) || !std::isfinite(_ref.first) || !std::isfinite(_ref.second)
		    || !std::isfinite(_ref.third) || !std::isfinite(out.velocity)) {
			return false;
		}

		out.throttle = cosine > .1 ? fmax(0., fmin(100., demand / cosine)) : 50.;
		return true;
	}

private:
	static constexpr double dt = 1. / 400.;
	AngleTracker::Jet _ref{};
	double _error{}, _rate{}, _second{};
	float _duration{};
	Command _mode{Command::Position};
	double _goal{}, _height{}, _speed{};
	bool _seeded{};
};
}
