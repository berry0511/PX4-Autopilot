#include "../HeadingTarget.hpp"
#include <cassert>

int main()
{
	const auto target = kty::headingTarget({300., 400.}, M_PI / 4., M_PI / 4., 250., 0., -1.);
	assert(target.valid && fabs(target.velocity(0) + 200.) < 1.e-10 && fabs(target.velocity(1) - 150.) < 1.e-10);
	assert(target.roll == .05 && target.pitch == -1.);
	const auto uncapped = kty::headingTarget({-10., -20.}, 1., -1., 0., .05, .01);
	assert(uncapped.valid && uncapped.velocity(0) == -10. && uncapped.velocity(1) == -20.);
	assert(uncapped.roll == .05 && uncapped.pitch == .05);
	assert(!kty::headingTarget({1., 2.}, NAN, 0., 0., 0., 0.).valid);
	assert(!kty::headingTarget({1., INFINITY}, 0., 0., 0., 0., 0.).valid);
	return 0;
}
