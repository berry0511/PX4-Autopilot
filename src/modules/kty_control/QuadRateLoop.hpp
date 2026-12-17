#pragma once

#include <stdint.h>
#include "QuadAllocation.hpp"
#include "RateObserver.hpp"
#include "VerticalObserver.hpp"

namespace kty
{
// Synchronous numerical replay only. Inputs are in the MAX reference domain.
class QuadRateLoop
{
public:
	struct Sample {
		uint64_t time_us{};
		matrix::Vector3d gyro{};
		matrix::Quatd tilt{}; // yaw removed, forward rotation for acceleration filtering
		double up_acceleration{}, cosine{};
		bool airborne{};
	};

	struct Target {
		matrix::Vector3d rate{}, acceleration{}, jerk{}; // post-tracker body rate branch
		double throttle{}, gain_scale{};
		bool pre_rp{}, pre_yaw{};
	};

	struct Trace {
		RateObserver::Estimate axes[3]{};
		VerticalObserver::Estimate vertical{};
		matrix::Vector3d request{}, filtered_acceleration{};
		QuadAllocation allocation{};
		uint64_t allocation_time{};
	};

	bool reset()
	{
		*this = {};
		_ready = _vertical.reset(800.) && _axes[0].reset({}) && _axes[1].reset({})
			 && _axes[2].reset(RateObserver::Profile::yaw(800.));
		return _ready;
	}

	bool step(const Sample &s, const Target &target, Trace &out)
	{
		out = {};
		if (!_ready || !s.time_us || (_last && (s.time_us <= _last || s.time_us - _last != 1250))
		    || !(s.cosine > 0. && s.cosine <= 1.) || !s.tilt.isAllFinite()
		    || fabs(s.tilt.norm_squared() - 1.) > 1.e-6 || !target.rate.isAllFinite()
		    || !target.acceleration.isAllFinite() || !target.jerk.isAllFinite()
		    || !(target.throttle >= 0. && std::isfinite(target.throttle))
		    || !(target.gain_scale > 0. && std::isfinite(target.gain_scale))) {
			return invalidate();
		}

		Trace frame{};
		matrix::Vector3d acceleration{};

		for (int i = 0; i < 3; ++i) {
			if (!_axes[i].correct(s.gyro(i), s.airborne, frame.axes[i])) {
				return invalidate();
			}

			acceleration(i) = frame.axes[i].acceleration;
		}

		if (!_vertical.correct(s.up_acceleration, frame.vertical)) {
			return invalidate();
		}

		if (_due) {
			// Before tracker advance: use its previous acceleration in the tilt frame.
			const auto error = _previous - s.tilt.rotateVector(acceleration);
			_delay += (error - _delay) * (8. * 2. * M_PI / 400.);
			_filtered = s.tilt.rotateVectorInverse(_previous - _delay);
			_previous = target.acceleration;
			_request = demand(target, frame.axes, _filtered, _scale);

			if (!QuadAllocation::solve(target.throttle, _hover, _request, _held)) {
				return invalidate();
			}

			_scale = target.gain_scale;
			_stamp = s.time_us;
			_hover = frame.vertical.hover;
		}

		for (int i = 0; i < 3; ++i) {
			if (!_axes[i].feedback(_held.realized(i), _scale)) {
				return invalidate();
			}
		}

		if (!_vertical.feedback(_held.collective, s.cosine)) {
			return invalidate();
		}

		frame.allocation = _held;
		frame.allocation_time = _stamp;
		frame.request = _request;
		frame.filtered_acceleration = _filtered;
		out = frame;
		_due = !_due;
		_last = s.time_us;
		return true;
	}

	static matrix::Vector3d demand(const Target &t, const RateObserver::Estimate (&axes)[3],
				     const matrix::Vector3d &acc, double scale)
	{
		matrix::Vector3d u{};

		for (int i = 0; i < 2; ++i) {
			const double desired = 10. * (t.rate(i) - axes[i].rate) + t.acceleration(i);
			const double slope = 10. * (t.acceleration(i) - acc(i)) + t.jerk(i);
			const double change = 36. * (desired - acc(i)) + slope;
			const double active = acc(i) - axes[i].filtered + static_cast<double>(.07f) * change;
			u(i) = (t.pre_rp ? active : 10. * t.rate(i)) / (5.5 * scale);
		}

		const double yaw = 5. * (t.rate(2) - axes[2].rate) + t.acceleration(2);
		u(2) = (t.pre_yaw ? yaw - axes[2].filtered : t.rate(2)) / scale;
		return u;
	}

private:
	bool invalidate()
	{
		*this = {};
		return false;
	}

	RateObserver _axes[3]{};
	VerticalObserver _vertical{};
	QuadAllocation _held{};
	matrix::Vector3d _previous{}, _delay{}, _filtered{}, _request{};
	uint64_t _last{}, _stamp{};
	double _scale{1.}, _hover{};
	bool _ready{}, _due{};
};
}
