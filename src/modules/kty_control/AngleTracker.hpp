#pragma once

#include <float.h>
#include <stdint.h>
#include <matrix/math.hpp>

namespace kty
{
// Default MAX angle branch, 400 Hz. All vectors are in the reference domain, radians.
class AngleTracker
{
	using V2 = matrix::Vector2<double>;
	using V3 = matrix::Vector3d;
	using Q = matrix::Quatd;
	static constexpr double dt = 1. / 400.;

public:
	enum class YawCommand : uint8_t { Angle, Rate, Lock };

	struct Jet {
		double value{}, first{}, second{}, third{};
	};

	// Compose the bounded proportional response with a time-varying error.
	static Jet response(double k, double limit, const Jet &e)
	{
		const double a = k / limit;
		const double t = tanh(a * e.value);
		const double slope = k * (1. - t * t);
		const double bend = -2. * a * t * slope;
		const double cubic = 2. * a * a * slope * (3. * t * t - 1.);
		return {limit * t, slope * e.first, slope * e.second + bend * e.first * e.first,
			slope * e.third + 3. * bend * e.first * e.second + cubic * e.first * e.first * e.first};
	}

private:
	struct Pair {
		V2 value{}, first{}, second{};
	};

	// Differentiate magnitude and direction separately; MAX gates the denominator
	// for the highest derivative in each stage, not each axis independently.
	static Pair radial(const V2 &x, const V2 &v, const V2 &a, double limit, bool second)
	{
		const double r = x.norm();

		if (r * r * (second ? r : 1.) < DBL_EPSILON) {
			return {};
		}

		const V2 n = x / r;
		const double speed = n.dot(v);
		const V2 dn = (v - n * speed) / r;
		const double accel = n.dot(a) + dn.dot(v);
		const V2 ddn = (a - n * accel - dn * (2. * speed)) / r;
		const Jet f = response(15., limit, {r, speed, accel});
		return {n * f.value, n * f.first + dn * f.value,
			n * f.second + dn * (2. * f.first) + ddn * f.value};
	}

	void advanceTilt(const V2 &goal)
	{
		const auto v = radial(goal - _angle, -_rate, -_acc, static_cast<double>(350.f * .0174532925f), true);
		const auto a = radial(v.value - _rate, v.first - _acc, {}, static_cast<double>(7000.f * .0174532925f), false);
		const V2 gap = a.value + v.first - _acc;
		const double r = gap.norm();
		const double bound = 1.e7 * M_PI / 180.;
		_jerk = a.first + v.second;

		if (r >= DBL_EPSILON) {
			_jerk += gap * (bound * tanh(25. * r / bound) / r);
		}

		_angle += _rate * dt;
		_rate += _acc * dt;
		_acc += _jerk * dt;
	}

	double advanceYaw(double goal, double measured, bool airborne, double measured_rate, YawCommand command)
	{
		if (command == YawCommand::Angle) {
			_mode = command;
			_hold = goal;

		} else if (command == YawCommand::Rate || _mode == YawCommand::Rate) {
			_mode = command;
		}

		_rate_step = _mode != YawCommand::Angle;

		if (!airborne) {
			_hold = measured;
			_yaw = {measured};
			return 0.;
		}

		// track3 bypasses position response, preserving x2..x4 across transitions.
		const Jet v = _rate_step ? Jet{_mode == YawCommand::Rate ? goal : 0.}
			      : response(2., 56. * M_PI / 180., {_hold - _yaw.value, -_yaw.first, -_yaw.second, -_yaw.third});
		const Jet a = response(5., static_cast<double>(1000.f * .0174532925f),
				      {v.value - _yaw.first, v.first - _yaw.second, v.second - _yaw.third});
		const Jet j = response(25., 1.e5, {a.value + v.first - _yaw.second, a.first + v.second - _yaw.third});
		const double snap = 25. * (j.value + a.first + v.second - _yaw.third) + j.first + a.second + v.third;
		_yaw.value += dt * _yaw.first;
		_yaw.first += dt * _yaw.second;
		_yaw.second += dt * _yaw.third;
		_yaw.third += dt * snap;

		if (_rate_step) {
			_yaw.value = _hold = measured;

			if (_mode == YawCommand::Lock && fabs(_yaw.first) <= .001 && fabs(measured_rate) <= .05) {
				_mode = YawCommand::Angle;
			}

			return _yaw.first;
		}

		double error = fmod(_yaw.value - measured, 2. * M_PI);

		if (fabs(error) > M_PI) {
			error -= copysign(2. * M_PI, error);
		}

		return fmax(-2.5, fmin(2.5, 4. * error + _yaw.first));
	}

	Q desiredTilt() const
	{
		const double angle = _angle.norm();

		if (angle > .01) {
			const double s = sin(.5 * angle) / angle;
			return Q{cos(.5 * angle), _angle(0) * s, _angle(1) * s, 0.};
		}

		const double r = .5 * _angle(0), p = .5 * _angle(1);
		return Q{cos(r) * cos(p), sin(r) * cos(p), cos(r) * sin(p), -sin(r) * sin(p)};
	}

	V2 _angle{}, _rate{}, _acc{}, _jerk{};
	Jet _yaw{};
	double _hold{};
	YawCommand _mode{YawCommand::Angle};
	bool _rate_step{};

public:
	double yawRate() const { return _yaw.first; }

	struct Output {
		double angle_error{};
		YawCommand yaw_mode{YawCommand::Angle}; // mode for next update
		V3 rate{}, acceleration{}, jerk{}, tracker_acceleration{};
	};

	bool advance(const V3 &goal, double yaw, bool airborne, const Q &tilt, const V3 &level_rate,
		     const V3 &level_acceleration, Output &out, YawCommand command = YawCommand::Angle)
	{
		out = {};

		if (command > YawCommand::Lock || !goal.isAllFinite() || !std::isfinite(yaw) || !tilt.isAllFinite()
		    || fabs(tilt.norm_squared() - 1.) > 1.e-6 || !level_rate.isAllFinite() || !level_acceleration.isAllFinite()) {
			*this = {};
			return false;
		}

		advanceTilt({goal(0), goal(1)});
		const double yaw_rate = advanceYaw(goal(2), yaw, airborne, level_rate(2), command);
		out.yaw_mode = _mode;
		Q delta = desiredTilt() * tilt.inversed();
		delta.normalize();
		const V3 axis{delta(1), delta(2), delta(3)};
		const double length = axis.norm();
		const double theta = 2. * atan2(length, delta(0));
		const double turn = theta > M_PI ? theta - 2. * M_PI : theta;
		const V3 rotation = axis * (length < DBL_EPSILON ? .5 : turn / length);
		const V3 velocity{_rate(0), _rate(1), _yaw.first};
		const V3 acceleration{_acc(0), _acc(1), _yaw.second};
		const V3 jerk{_jerk(0), _jerk(1), _yaw.third};
		V3 d1 = (velocity - level_rate) * 4. + acceleration;
		V3 d2 = (acceleration - level_acceleration) * 4. + jerk;

		if (!airborne) {
			d1(2) = d2(2) = 0.;

		} else if (_rate_step) {
			// The lock-completion tick is still a track3 feed-forward step.
			d1(2) = _yaw.second;
			d2(2) = _yaw.third;
		}

		out.angle_error = rotation.norm();
		out.rate = tilt.rotateVectorInverse(rotation * 4. + V3{_rate(0), _rate(1), yaw_rate});
		out.acceleration = tilt.rotateVectorInverse(d1);
		out.jerk = tilt.rotateVectorInverse(d2);
		out.tracker_acceleration = acceleration;

		if (!out.rate.isAllFinite() || !out.acceleration.isAllFinite() || !out.jerk.isAllFinite()
		    || !acceleration.isAllFinite() || !std::isfinite(_yaw.value)) {
			*this = {};
			out = {};
			return false;
		}

		return true;
	}
};
}
