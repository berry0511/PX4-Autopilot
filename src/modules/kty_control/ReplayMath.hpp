#pragma once
#include "../kty_estimator/TrackingDifferentiator.hpp"
#include <cmath>
#include <float.h>

namespace kty::replay
{
using Q = matrix::Quatd;
using Vec = matrix::Vector3d;
using Grid = double[513];
using ::fma;

// A single rounding order for the offline ENU / FLU feedback loop.
// Normalize via the reciprocal after accumulating x, w, y, z.
inline Q unit(double w, double x, double y, double z)
{
	const double k = 1. / sqrt(fma(z, z, fma(y, y, fma(w, w, x * x))));
	return {w * k, x * k, y * k, z * k};
}
inline Q product(const Q &g, const Q &u)
{
	const double w = g(0), x = g(1), y = g(2), z = g(3), a = u(0), b = u(1), c = u(2), d = u(3);
	return unit(fma(-z, d, fma(-y, c, fma(w, a, -x * b))), fma(-z, c, fma(y, d, fma(w, b, x * a))),
		    fma(z, b, fma(-x, d, fma(w, c, y * a))), fma(z, a, fma(-y, b, fma(w, d, x * c))));
}
inline double dot(const Vec &a, const Vec &b) { return fma(a(2), b(2), fma(a(0), b(0), a(1) * b(1))); }
// MAX left multiplication (FLU -> ENU), or transpose for the absolute heading reference.
inline Vec transform(const Q &q, const Vec &v, bool inverse = false)
{
	const double w = q(0), x = q(1), y = q(2), z = q(3);
	const double a = w * w, b = x * x, c = y * y, d = z * z;
	const double s = inverse ? -2. : 2.;
	const double X = v(0), Y = v(1), Z = v(2);
	return {
	    fma(Z, 2. * (x * z + (inverse ? -w * y : w * y)), fma(X, a + b - c - d, Y * (2. * (x * y) - s * (w * z)))),
	    fma(Z, 2. * (y * z + (inverse ? w * x : -w * x)), fma(X, 2. * (x * y) + s * (w * z), Y * (a - b + c - d))),
	    fma(Z, a - b - c + d, fma(X, 2. * (x * z) - s * (w * y), Y * (2. * (y * z) + s * (w * x))))};
}

// Cubic Hermite interpolation. Supply a fixed 512-interval sine grid
// including its endpoint. The grid contains no estimator state.
inline void circle(double angle, const Grid &table, double &sn, double &cs)
{
	if (!std::isfinite(angle)) {
		sn = cs = NAN;
		return;
	}
	const double h = .0122718463030;
	const double turns = fabs(angle) * 0x1.45f306dc9c883p-3;
	const double p = (turns - trunc(turns)) * 512.;
	const unsigned j = unsigned(p) & 511u, k = (j + 128u) & 511u;
	const double t = p - j, u = table[j], v = table[j + 1], a = table[k], b = table[k + 1];
	const double s2 = fma(3., v - u, -h * fma(2., a, b));
	const double s3 = fma(h, a + b, -2. * (v - u));
	const double c2 = fma(3., b - a, h * fma(2., u, v));
	const double c3 = fma(h, -v - u, -2. * (b - a));
	sn = copysign(1., angle) * fma(t, fma(t, fma(t, s3, s2), h * a), u);
	cs = fma(t, fma(t, fma(t, c3, c2), -h * u), a);
}

// Unit quaternion for an incremental rotation vector, not Euler angles.
inline Q increment(const Vec &v, const Grid &grid, const Q &prior = {})
{
	const double n = sqrt(dot(v, v));
	if (.5 * n < DBL_EPSILON) {
		return prior;
	}
	double sn, cs;
	circle(.5 * n, grid, sn, cs);
	const double scale = sn / n;
	return product(Q{cs, v(0) * scale, v(1) * scale, v(2) * scale}, prior);
}

// Keep the old derivative states for the entire fourth-order update.
inline bool advance(TrackingDifferentiator &s, const Vec &raw, double dt, double p)
{
	if (!raw.isAllFinite() || !(dt > 0. && p > 0. && dt * p < 1.)) {
		return false;
	}
	for (int i = 0; i < 3; i++) {
		const double a = s.value(i), b = s.rate(i), c = s.second(i), d = s.third(i);
		const double t = b + (a - raw(i)) * p;
		const double u = -b * p;
		const double v = -c * p;
		const double r = c + (t * p - u);
		const double z = fma(p, u - c, v);
		const double f = fma(p, d + (r * p - z), fma(p, d - z, fma(p, d - v, p * d)));

		s.value(i) = fma(dt, b, a);
		s.rate(i) = fma(dt, c, b);
		s.second(i) = fma(dt, d, c);
		s.third(i) = fma(-f, dt, d);
	}
	return s.value.isAllFinite() && s.rate.isAllFinite() && s.second.isAllFinite() && s.third.isAllFinite();
}
} // namespace kty::replay
