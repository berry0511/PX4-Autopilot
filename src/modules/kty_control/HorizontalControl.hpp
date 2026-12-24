#pragma once

#include <lib/kty/Timing.hpp>
#include <float.h>
#include <stdint.h>
#include <matrix/math.hpp>

namespace kty
{
// Default MAX position hold and velocity branches, ENU cm and seconds.
class HorizontalControl
{
	using V = matrix::Vector2<double>;
	using D = matrix::Dcm2<double>;
	static constexpr double g = 980.665;

public:
	enum class Command : uint8_t { Position, Velocity, Lock, LockFast, OffboardPosition, OffboardVelocity, Continue };

	struct Input {
		V position{}, velocity{}, goal{}, wind{}; // goal: cm or cm/s; wind: estimated cm/s²
		V feed_velocity{}, feed_acceleration{}; // Offboard only, ENU cm/s and cm/s²
		double roll_limit{-1.}, pitch_limit{-1.};
		double brake_limit{-1.}; // optional MAX lock command argument, cm/s²
		Command command{Command::Position};
		bool pilot_velocity{};

		bool valid() const
		{
			return command <= Command::Continue && std::isfinite(brake_limit)
			       && feed_velocity.isAllFinite() && feed_acceleration.isAllFinite()
			       && position.isAllFinite() && velocity.isAllFinite() && goal.isAllFinite()
			       && std::isfinite(wind.norm()) && std::isfinite(roll_limit) && std::isfinite(pitch_limit)
			       && roll_limit < M_PI_2 && pitch_limit < M_PI_2;
		}
	};

	struct Output {
		V velocity{}, acceleration{}, tilt{};
		Command mode{Command::Position}; // next update
	};

	// On an in-flight enable MAX seeds braking from that sample, even
	// when the next horizontal update is one observer tick later.
	void seedVelocity(const V &velocity)
	{
		_expected = velocity;
		_started = true;
	}

	bool advance(const Input &in, bool airborne, double yaw, double tracker_rate, Output &out,
		     const V &tilt_area = {})
	{
		out = {};

		if (!in.valid() || !std::isfinite(yaw) || !std::isfinite(tracker_rate)) {
			return false;
		}

		if (!_started) {
			seedVelocity(in.velocity);
		}

		switch (in.command) {
		case Command::Position:
			_position = in.goal;
			_mode = in.command;
			break;

		case Command::Velocity:
			_velocity = in.goal;
			_roll = in.roll_limit;
			_pitch = in.pitch_limit;
			_mode = in.command;
			break;

		case Command::Lock:
		case Command::LockFast:
			if (_mode != Command::Position) {
				_limit = in.brake_limit > 50. ? in.brake_limit : 600.;

				if (_mode != Command::Lock) {
					const bool fast = in.command == Command::LockFast;
					_deceleration = fast ? 600. : 0.;

					if (fast) {
						_expected.zero();
					}

					_mode = Command::Lock;
				}
			}

			break;

		case Command::OffboardPosition:
			_position = in.goal;
			[[fallthrough]];
		case Command::OffboardVelocity:
			_velocity = in.feed_velocity;
			_feed = in.feed_acceleration;
			_mode = in.command;
			break;

		case Command::Continue:
			break;
		}

		if (!airborne) {
			if (_mode == Command::OffboardVelocity || _mode == Command::OffboardPosition) {
				_position = in.position;

			} else if (_mode != Command::Velocity) {
				if (_mode == Command::Lock) {
					_wait = 0;
				}

				_position = in.position;
				_mode = Command::Position;
			}

			out.mode = _mode;
			return true;
		}

		V feed{};
		const bool speed_mode = _mode == Command::Velocity;

		if (speed_mode) {
			out.velocity = _velocity;
			const V &v = _velocity.norm_squared() > in.velocity.norm_squared() ? in.velocity : _velocity;
			feed = V{-v(1), v(0)} * tracker_rate;

		} else if (_mode == Command::OffboardVelocity) {
			out.velocity = _velocity;
			feed = _feed * .5;

		} else if (_mode == Command::Lock) {
			const double length = _expected.norm();

			if (length > _deceleration * dt) {
				_wait = 0;
				_expected -= _expected * ((1. / length) * _deceleration * dt);
				out.velocity = _expected;

			} else if (++_wait >= Timing::control_hz) {
				_wait = 0;
				_position = in.position + in.velocity * .5;
				_mode = Command::Position;
			}

			if (_mode == Command::Lock) {
				_deceleration = fmax(10., fmin(_limit, _deceleration + dt * 2000.));
			}

		} else {
			// MAX uses half the radial derivative, but full acceleration for PVA.
			const bool pva = _mode == Command::OffboardPosition;
			const double cap = pva ? 1500. : 200.;

			if (pva) {
				out.velocity = _velocity;
				feed = _feed;
			}

			const V error = _position - in.position;
			const double r = error.norm();

			if (r * r * r >= DBL_EPSILON) {
				const V n = error / r;
				const V derivative = out.velocity - in.velocity;
				const double dr = n.dot(derivative);
				const double f = tanh(r / cap);
				out.velocity += n * (cap * f);
				feed += (n * ((1. - f * f) * dr) + (derivative - n * dr) * (cap * f / r)) * .5;
			}
		}

		V dv = out.velocity - in.velocity;

		// POSCTL stick only. Credit the expected speed gained while
		// leveling, projected onto the remaining ENU error. Never add
		// lateral demand or reverse the error on prediction alone.
		if (in.pilot_velocity && in.command == Command::Velocity && dv.norm_squared() >= DBL_EPSILON) {
			const V coast = D(yaw) * V{tilt_area(1), -tilt_area(0)} * g;
			const double fraction = dv.dot(coast) / dv.norm_squared();

			if (!std::isfinite(fraction)) { return false; }

			dv *= 1. - fmax(0., fmin(1., fraction));
		}

		const double speed = dv.norm();
		const double gain = speed_mode ? 4. : 2.;
		out.acceleration = feed;

		if (speed * speed >= DBL_EPSILON) {
			out.acceleration += dv * (600. * tanh(gain * speed / 600.) / speed);
		}

		out.mode = _mode;

		if (!updateExpected(out.acceleration, in.velocity, gain)) {
			return false;
		}

		// MAX commands T3 directly, not the integrated jerk state.
		const double wind = in.wind.norm();

		if (wind < 300.) {
			_heading = yaw;

		} else {
			_heading += tracker_rate * dt;
			_heading = wrap(_heading + (2.5 / wind) * wrap(yaw - _heading));
		}

		const D inverse(-_heading);
		V body = inverse * out.acceleration;

		if (speed_mode && _roll > 0.) {
			const double side = g * tan(_roll);

			if (_pitch > 0.) {
				const V center = D(-yaw) * feed;
				const V limit{g * tan(_pitch), side};

				for (int i = 0; i < 2; ++i) {
					body(i) = fmax(center(i) - limit(i), fmin(center(i) + limit(i), body(i)));
				}

			} else if (body.norm() > side) {
				body *= side / body.norm();
			}
		}

		body -= inverse * in.wind;
		out.tilt = V{atan2(-body(1), g), atan2(body(0), g)};
		constexpr double max_lean = 35.f * .0174532925f;
		const double angle = out.tilt.norm();

		if (angle > max_lean) {
			out.tilt *= max_lean / angle;
		}

		return out.velocity.isAllFinite() && out.acceleration.isAllFinite() && out.tilt.isAllFinite();
	}

private:
	// Preserve both endpoints: the reference uses strict comparisons at +/-pi.
	static double wrap(double angle)
	{
		const double r = fmod(angle, 2. * M_PI);
		return fabs(r) > M_PI ? r - copysign(2. * M_PI, r) : r;
	}

	// TD3_Lite filters T3 only for the *next* brake entry, not the tilt demand.
	bool updateExpected(const V &demand, const V &velocity, double gain)
	{
		const V v = (demand - _filtered) * 15.;
		const V a = (v - _rate) * 15. - _rate * 15.;
		const V j = (a - _second) * 25. + (_rate * -15. - _second) * 15. - _second * 15.;
		_filtered += _rate * dt;
		_rate += _second * dt;
		_second += j * dt;

		if (_mode != Command::Lock) {
			const double square = velocity.norm_squared();

			if (square < 1.e-6) {
				_expected.zero();

			} else {
				const double length = sqrt(square);
				const double decel = -velocity.dot(_filtered) * (1. / length);
				_expected = decel < 0. ? velocity : velocity * (fmax(0., length - decel / gain) / length);
			}
		}

		return _filtered.isAllFinite() && _rate.isAllFinite() && _second.isAllFinite()
		       && _expected.isAllFinite() && _position.isAllFinite();
	}

	static constexpr double dt = Timing::control_dt;
	V _position{}, _velocity{}, _feed{}, _expected{}, _filtered{}, _rate{}, _second{};
	double _roll{-1.}, _pitch{-1.}, _limit{600.}, _deceleration{}, _heading{};
	unsigned _wait{};
	Command _mode{Command::Lock};
	bool _started{};
};
}
