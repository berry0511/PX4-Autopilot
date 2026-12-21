// Standalone regression. No uORB or simulation input.
#include "../TiltCorrection.hpp"
#include <cassert>

int main()
{
	using V = matrix::Vector3d;
	const matrix::Quatd identity{};
	const V up{0., 0., 980.665};
	const auto near = [](const V &a, const V &b) { return (a - b).norm() < 1.e-12; };

	// Score the relative force even when a correction would cancel the tilt.
	const V relative{1., 0., -1.};
	assert(near(kty::accMid(relative), {100., 0., 100.}));
	assert(near(kty::pureHealthError(relative), {0., -M_PI / 4., 0.}));
	assert(near(kty::pureHealthError({0., 1., -1.}), {-M_PI / 4., 0., 0.}));
	assert(near(kty::pureHealthError({0., 0., 1.}), {-M_PI, 0., 0.}));

	// With no tilt axis the horizontal acceleration remains observable.
	assert(near(kty::aidedError(identity, identity, up, {980.665, 0., 0.}), {0., M_PI / 4., 0.}));
	assert(near(kty::aidedError(identity, identity, -up, {}), {-M_PI, 0., 0.}));
	// A nonzero tilt axis rejects the orthogonal part of the error.
	assert(near(kty::aidedError(identity, identity, {980.665, 0., 980.665}, {980.665, 100., 0.}), {}));

	V attitude{}, bias{};
	kty::aidedSteps({0., 1., 0.}, .45, .1, 2., .5, .004, attitude, bias);
	assert(near(attitude, {0., .00216, 0.}));
	assert(near(bias, {0., .0004, 0.}));
	assert(near(kty::biasStep(identity, identity, bias, {}, .01, true), {0., -1.8e-6, 0.}));
	assert(near(kty::biasStep(identity, identity, bias, {M_PI / 180., 0., 0.}, .01, false), {}));
	assert(near(kty::tiltStep({0., 1., 0.}, .45, 2., .5, .004), {0., .0018, 0.}));
}
