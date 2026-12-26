#include "../PilotModes.hpp"
#include "../../kty_estimator/HeadingFrames.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

int main()
{
	using namespace kty;
	const double dt = 1. / Timing::observer_hz;
	for (double declination : {-6.29267, 0., 13.5}) {
		HeadingFrames f{};
		f.alignNorth(declination, dt, true);
		f.seedMagnetic(0., .5);
		for (int i = 0; i < 20; ++i) {
			f.alignNorth(declination, dt, true);
			f.alignNorth(45., dt, false);
			f.alignNorth(NAN, dt, true);
		}

		const double yaw = matrix::Euler<double>(f.attitude(matrix::Quatd{})).psi();
		assert(fabs(yaw - declination * M_PI / 180.) < 1.e-8);
		const double enu = M_PI / 2. - yaw;
		for (double span : {50., 100., 200., 300.}) {
			HorizontalControl::Input u{};
			PilotModes::velocityIntent(u, enu, PilotModes::stick(1.), 0., span);
			assert(fabs(u.goal(1) - .9 * span * cos(yaw)) < 1.e-5);
			assert(fabs(u.goal(0) - .9 * span * sin(yaw)) < 1.e-5);
			PilotModes::velocityIntent(u, enu, .9, -.9, span);
			assert(fabs(u.goal.norm() - span) < 1.e-5);
		}
	}
	HeadingFrames late{};
	late.seedMagnetic(0., .5);
	for (int i = 0; i < Timing::observer_hz; ++i) { late.alignNorth(-6., dt, true); }

	assert(fabs(late.declination_deg + 1.) < 1.e-8);
	late.alignNorth(-6., dt, false);
	late.alignNorth(75., .1, true);
	assert(fabs(late.declination_deg + 1.) < 1.e-8);
	late.dao_connected = true;
	late.alignNorth(-6., dt, true);
	assert(fabs(late.declination_deg + 1.) < 1.e-8);
	printf("PASS %u Hz NED north, ENU pilot, late/disarmed/armed, DAO and speed span\n", Timing::observer_hz);
}
