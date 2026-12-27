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
		for (double span : {25., 50., 100., 200., 300., 1000., 2000.}) {
			HorizontalControl::Input u{};
			PilotModes::velocityIntent(u, enu, PilotModes::stick(1.), 0., span);
			assert(fabs(u.goal(1) - .9 * span * cos(yaw)) < 1.e-5);
			assert(fabs(u.goal(0) - .9 * span * sin(yaw)) < 1.e-5);
			PilotModes::velocityIntent(u, enu, .9, -.9, span);
			assert(fabs(u.goal.norm() - span) < 1.e-5);
		}
	}
	PilotModes modes;
	for (float limit : {0.f, .25f, 4.f, 12.f, 20.f}) {
		modes.setManualSpeed(10.f, limit);
		assert(modes.speed_cm_s == 100. * fmin(10., double(limit)));
	}

	for (float invalid : {0.f, -1.f, NAN, INFINITY}) {
		modes.setManualSpeed(invalid, 10.f);
		assert(modes.speed_cm_s == 0.);
		modes.setManualSpeed(10.f, invalid);
		assert(modes.speed_cm_s == 0.);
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
