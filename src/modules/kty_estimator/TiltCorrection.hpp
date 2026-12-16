#pragma once

#include <matrix/math.hpp>
#include <float.h>

namespace kty
{
inline matrix::Vector3d biasStep(const matrix::Quatd &alignment, const matrix::Quatd &integral,
			       const matrix::Vector3d &step, const matrix::Vector3d &gyro, double gain, bool in_flight)
{
	constexpr double threshold = M_PI / 180.;

	if (!(gyro.norm_squared() < threshold * threshold)) {
		return {};
	}

	auto attitude = alignment * integral;
	attitude.normalize();
	return attitude.rotateVectorInverse(step) * (-gain * (in_flight ? 0.45 : 1.));
}

// Cap the rotation before applying the weight and proportional gain.
inline matrix::Vector3d tiltStep(const matrix::Vector3d &error, double limit, double gain, double weight, double dt)
{
	const double n2 = error.norm_squared();
	const double scale = n2 > limit * limit ? sqrt(limit * limit / n2) : 1.;
	return (error * scale) * (dt * (weight * gain));
}

// Input vectors use the MAX right-handed Z-up basis and cm/s^2.
// The fallback axis for an antiparallel pair is basis dependent.
inline matrix::Vector3d directionError(const matrix::Vector3d &v, const matrix::Vector3d &ref)
{
	auto axis = v % ref;
	const double n = axis.norm();
	const double dot = v.dot(ref);

	if (n >= DBL_EPSILON) {
		return axis * (atan2(n, dot) / n);
	}

	if (dot > 0.) {
		return {};
	}

	axis = {v(1) + v(2), -v(0), -v(0)};
	const double length = axis.norm();
	return axis * (M_PI / (length < DBL_EPSILON ? 1. : length));
}

// The history and pure health share the gyro-relative sample, before alignment.
inline matrix::Vector3d accMid(const matrix::Vector3d &relative_frd)
{
	return {relative_frd(0) * 100., -relative_frd(1) * 100., -relative_frd(2) * 100.};
}

inline matrix::Vector3d pureHealthError(const matrix::Vector3d &relative_frd)
{
	return directionError(accMid(relative_frd), {0., 0., 1.});
}

// Selected observation only. Neither heading nor correction includes the gyro integral.
// mid is already in the delayed gyro frame; position is the selected TD4 acceleration.
inline matrix::Vector3d aidedError(const matrix::Quatd &correction, const matrix::Quatd &heading,
				  const matrix::Vector3d &mid, const matrix::Vector3d &position)
{
	const auto delayed = correction.rotateVector(mid);
	const auto gravity = directionError(delayed, {0., 0., 1.});
	const auto reference = heading.rotateVectorInverse(position + matrix::Vector3d{0., 0., 980.665});
	const auto error = directionError(delayed, reference);
	const double n = gravity.norm();

	if (n < DBL_EPSILON) {
		return error;
	}

	const auto unit = gravity * (1. / n);
	return unit * unit.dot(error);
}

// Independent limits on the same residual. The bias path must not reuse the capped attitude step.
inline void aidedSteps(const matrix::Vector3d &error, double acc_limit, double gyro_limit,
		       double gain, double weight, double dt, matrix::Vector3d &attitude, matrix::Vector3d &bias_input)
{
	attitude = tiltStep(error, 1.2 * acc_limit, gain, weight, dt);
	bias_input = tiltStep(error, gyro_limit, gain, weight, dt);
}
} // namespace kty
