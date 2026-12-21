#pragma once
#include "../kty_estimator/TiltCorrection.hpp"
#include "ReplayMath.hpp"

namespace kty
{
// Offline acquisition and tracking. Gyro integration is FRD,
// joint maps FLU to ENU. All specific forces are in cm/s^2.
struct AttitudeReplay {
	using Q = matrix::Quatd;
	using Vec = matrix::Vector3d;
	struct Gains {
		double acc_limit, gyro_limit, p, i;
	};
	struct Aid {
		Vec delayed_flu, acceleration_enu;
	};
	Q integral{}, joint{};
	Vec bias{}, previous{};
	TrackingDifferentiator force{}, change{};
	bool initialized{};
	unsigned phase{};
	double pending_dt{};

	// MS_Attitude_GyroIntegral +44c. Derivative and norm do not round
	// like multiplying by a matrix::AxisAngle increment.
	static Q integrate(const Q &q, const Vec &v)
	{
		const double a = v(0), b = v(1), c = v(2), w = q(0), x = q(1), y = q(2), z = q(3);
		return replay::unit(
		    ::fma(-.5, ::fma(z, c, ::fma(x, a, b * y)), w), ::fma(.5, ::fma(-z, b, ::fma(w, a, c * y)), x),
		    ::fma(.5, ::fma(z, a, ::fma(w, b, -x * c)), y), ::fma(.5, ::fma(-y, a, ::fma(w, c, b * x)), z));
	}
	static Vec flu(const Vec &v) { return {v(0), -v(1), -v(2)}; }
	bool predict(const Vec &gyro_frd, const Vec &specific_frd, double dt, double gain)
	{
		return (!phase || phase == 20000) && step(gyro_frd, specific_frd, dt, gain, nullptr, false);
	}

	// Default (no external INS) acquisition. Eligibility is supplied by the caller.
	// pending_dt becomes nonzero on the first tick requiring correct().
	bool startDefault(const Vec &gyro_frd, const Vec &specific_frd, double dt, float gain, bool eligible,
			  const replay::Grid &grid)
	{
		return phase < 20000 && (phase || !initialized) && step(gyro_frd, specific_frd, dt, gain, &grid, eligible);
	}

private:
	bool step(const Vec &gyro_frd, const Vec &specific_frd, double dt, double gain, const replay::Grid *grid, bool eligible)
	{
		if (pending_dt > 0. || !gyro_frd.isAllFinite() || !specific_frd.isAllFinite() ||
		    !(dt > 0. && gain > 0. && dt * gain < 1.)) {
			return false;
		}
		const Q q = integrate(integral, (gyro_frd - bias) * dt);
		const Vec t = (Vec{q(1), q(2), q(3)} % specific_frd) * 2.;
		Vec rotated;
		for (int i = 0; i < 3; i++) {
			const int j = (i + 1) % 3, k = (i + 2) % 3;
			rotated(i) = specific_frd(i) + q(0) * t(i) + q(j + 1) * t(k) - q(k + 1) * t(j);
		}
		auto a = force, d = change;
		if (!initialized) {
			a.value = rotated;
		}
		if (grid) {
			const bool fast = phase < 3000;
			const double acquisition_gain = fast ? static_cast<double>(30.f * static_cast<float>(gain)) : gain;
			if (!q.isAllFinite() || !replay::advance(a, rotated, dt, acquisition_gain)) {
				return false;
			}
			if (fast || !eligible) {
				integral = q;
				force = a;
				previous = rotated;
				initialized = true;
				if (fast) {
					++phase;
				}
				return true;
			}
			// +4ad4 preserves values; +44c tracks the same sample again.
			a.rate.zero();
			a.second.zero();
			a.third.zero();
		}
		const Vec derivative = initialized ? (rotated - previous) * (1. / dt) : Vec{};
		if (!q.isAllFinite() || !replay::advance(a, rotated, dt, gain) ||
		    !replay::advance(d, derivative, dt, gain)) {
			return false;
		}
		if (grid) {
			const Vec v = flu(a.value);
			if (!(v.norm_squared() > 0.)) {
				return false;
			}
			const Q seed = replay::increment(direction(v, {0., 0., 1.}, -v, true), *grid);
			if (!seed.isAllFinite()) {
				return false;
			}
			joint = seed;
			phase = 20000;
		}
		integral = q;
		force = a;
		change = d;
		previous = rotated;
		initialized = true;
		pending_dt = dt;
		return true;
	}

public:
	// Explicit negative components keep the fused cross-product order.
	static Vec direction(const Vec &a, const Vec &b, const Vec &negative, bool up = false)
	{
		const Vec cross = up ? Vec{a(1) + a(2) * (-0.), ::fma(a(2), 0., -a(0)), ::fma(a(0), 0., a(1) * (-0.))}
				     : Vec{::fma(a(1), b(2), negative(2) * b(1)), ::fma(a(2), b(0), negative(0) * b(2)),
					   ::fma(a(0), b(1), negative(1) * b(0))};
		const double n = sqrt(replay::dot(cross, cross)), p = replay::dot(a, b);
		if (n >= DBL_EPSILON) {
			return cross * (atan2(n, p) / n);
		}
		if (p > 0.) {
			return {};
		}
		const Vec axis{a(1) + a(2), negative(0), negative(0)};
		const double length = sqrt(replay::dot(axis, axis));
		return (axis * (length < DBL_EPSILON ? 1. : 1. / length)) * M_PI;
	}

	static Vec aided(const Q &q, const Q &absolute, const Aid &aid)
	{
		const Vec &v = aid.delayed_flu;
		const Vec a = replay::transform(q, v);
		const double w = q(0), x = q(1), y = q(2), z = q(3);
		const double A = w * w, B = x * x, C = y * y, D = z * z;
		const Vec neg{::fma(-2. * (x * z + w * y), v(2),
				    -::fma(v(0), A + B - C - D, v(1) * (2. * (x * y) - 2. * (w * z)))),
			      ::fma(-2. * (y * z - w * x), v(2),
				    -::fma(v(0), 2. * (x * y) + 2. * (w * z), v(1) * (A - B + C - D))),
			      ::fma(-(A - B - C + D), v(2),
				    -::fma(v(0), 2. * (x * z) - 2. * (w * y), v(1) * (2. * (y * z) + 2. * (w * x))))};
		const Vec ref = replay::transform(absolute, aid.acceleration_enu + Vec{0., 0., 980.665}, true);
		const auto gravity = direction(a, {0., 0., 1.}, neg, true);
		const auto obs = direction(a, ref, neg);
		const double n = sqrt(replay::dot(gravity, gravity));
		if (n < DBL_EPSILON) {
			return obs;
		}
		const Vec axis = gravity * (1. / n);
		return axis * replay::dot(obs, axis);
	}

	// +37c2..385e: both limits compare against the same Y-X-Z fused sum.
	static void limitAid(const Vec &error, const Gains &g, double weight, double dt, Vec &step, Vec &bi)
	{
		const double n2 = replay::dot(error, error);
		const double factor = dt * (weight * g.p);
		auto bounded = [&](double limit) {
			const double cap = limit * limit;
			return (error * (n2 > cap ? sqrt(cap / n2) : 1.)) * factor;
		};
		step = bounded(1.2 * g.acc_limit);
		bi = bounded(g.gyro_limit);
	}

	// Ground replay only. The rate gate uses the supplied filtered gyro,
	// not the rate used to propagate the integral.
	bool correct(double yaw_delta, const Q &absolute, const Aid *aid, const Vec &filtered_gyro, const Gains &g,
		     double weight, const replay::Grid &grid)
	{
		if (!(pending_dt > 0.) || !std::isfinite(yaw_delta) || !absolute.isAllFinite() ||
		    !filtered_gyro.isAllFinite() || !(weight >= 0. && weight <= 1.) ||
		    !(g.acc_limit >= 0. && g.gyro_limit >= 0. && g.p >= 0. && g.i >= 0.) ||
		    !std::isfinite(g.acc_limit) || !std::isfinite(g.gyro_limit) || !std::isfinite(g.p) ||
		    !std::isfinite(g.i)) {
			return false;
		}
		Q next = replay::increment({0., 0., yaw_delta}, grid, joint);
		Vec increment{}, synced = change.value;
		if (weight > 0.) {
			Vec step{}, bi{};
			if (aid) {
				if (!aid->delayed_flu.isAllFinite() || !aid->acceleration_enu.isAllFinite()) {
					return false;
				}
				limitAid(aided(next, absolute, *aid), g, weight, pending_dt, step, bi);
			} else {
				const auto v = replay::transform(next, flu(force.value));
				const auto up = direction(v, {0., 0., 1.}, -v, true);
				const auto ned = tiltStep({up(1), up(0), -up(2)}, g.acc_limit, g.p, weight, pending_dt);
				step = bi = Vec{ned(1), ned(0), -ned(2)};
			}
			constexpr double limit = M_PI / 180.;
			if (replay::dot(filtered_gyro, filtered_gyro) < limit * limit) {
				const auto body =
				    replay::product(next, Q{integral(0), integral(1), -integral(2), -integral(3)});
				increment = flu(replay::transform(body, bi, true)) * (-g.i);
			}
			// Only the derivative tracker's value changes; its higher states survive.
			const Q u{integral(0), integral(1), -integral(2), -integral(3)};
			const Vec acc = replay::transform(u, flu(force.value), true);
			const Vec prior = replay::transform(u, flu(change.value), true);
			const Vec b = flu(increment);
			const Vec cross{::fma(b(1), acc(2), -b(2) * acc(1)),
					::fma(b(2), acc(0), -b(0) * acc(2)),
					::fma(b(0), acc(1), -b(1) * acc(0))};
			synced = flu(replay::transform(u, prior - cross));
			next = replay::increment(step, grid, next);
		}
		if (!next.isAllFinite() || !(bias + increment).isAllFinite() || !synced.isAllFinite()) {
			return false;
		}
		joint = next;
		bias += increment;
		change.value = synced;
		pending_dt = 0.;
		return true;
	}

	Q attitude(const Q &absolute) const
	{
		constexpr double r = .7071067811865475244;
		const auto &q = joint;
		const Q ned{r * (q(0) + q(3)), r * (q(1) + q(2)), r * (q(1) - q(2)), r * (q(0) - q(3))};
		Q result = Q{absolute(0), absolute(2), absolute(1), -absolute(3)} * ned * integral;
		result.normalize();
		return result;
	}
};
} // namespace kty
