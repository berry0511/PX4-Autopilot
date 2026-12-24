#include "../DirectLand.hpp"
#include <cassert>
#include <cfloat>

int main()
{
	using Land = kty::DirectLand;
	using R = Land::Result;
#ifdef KTY_PX4_ALLOCATION
	kty::QuadRateLoop::Trace command{};
	command.allocation_time = 4000;
	command.request = {1., -2., 3.};
	command.throttle = 45.;
	command.allocation.realized = {-2., 3., 1.};
	command.allocation.collective = 68.;
	Land::resolveRampCancel(command);
	assert(command.request.norm() < 1.e-10 && fabs(command.throttle) < 1.e-10);
	command.flight.airborne = true;
	Land::resolveRampCancel(command);
	assert((command.request - command.allocation.realized).norm() < 1.e-10);
	assert(fabs(command.throttle - 68.) < 1.e-10 && command.allocation_time == 4000);
#endif
	Land mode;
	Land::Input s{true, true, true, true, false, {12., -31.}, 2100., 100.};
	Land::XY::Input xy{};
	Land::Z::Input z{};
	kty::QuadRateLoop::AngleTarget t{};

	// Live SITL guidance does not turn the MAX ground flag into a disarm command.
	assert(mode.enter(true, true, 0.));
	assert(mode.guide(s).result == R::Brake);
	s.airborne = false;
	assert(mode.guide(s).result == R::Descend);
	s.airborne = true;
	assert(mode.guide(s).result == R::Descend);
	assert(mode.enter(true, true, 0.));
	assert(mode.guide(s).result == R::Brake);

	assert(!mode.enter(false, true));
	assert(!mode.enter(true, false));
	assert(!mode.enter(true, true, DBL_MAX));
	assert(mode.step(s).result == R::Invalid);
	assert(mode.enter(true, true));
	assert(mode.step(s).apply(xy, z, t));
	assert(xy.command == Land::XY::Command::Lock && z.command == Land::Z::Command::Lock);
	assert(mode.step(s).speed == -50.); // absent altitude is not zero

	assert(mode.enter(true, true, 0.));
	s.z_hold = false;
	assert(mode.step(s).result == R::Brake && !mode.descending());
	s.z_hold = true;
	assert(mode.step(s).result == R::Brake && mode.descending());
	s.home = 1800.;
	s.xy(0) += 1.;
	auto d = mode.step(s);
	assert(d.result == R::Descend && d.speed == -350. && d.target(0) == 12.);
	xy.feed_velocity(0) = 40.;
	xy.feed_acceleration(1) = 10.;
	assert(d.apply(xy, z, t));
	assert(xy.command == Land::XY::Command::OffboardPosition && xy.goal(1) == -31.);
	assert(xy.feed_velocity.norm() == 0. && xy.feed_acceleration.norm() == 0.);
	assert(z.command == Land::Z::Command::Velocity && z.goal == -350. && t.yaw_command == Land::Yaw::Lock);

	s.range = 1350.;
	s.automatic = true;
	d = mode.step(s);
	assert(d.speed == -200. && d.yaw == Land::Yaw::Continue);
	s.enabled = s.airborne = false;
	d = mode.step(s);
	assert(d.result == R::WaitPosition && !d.apply(xy, z, t));
	assert(!mode.descending());
	s.enabled = s.airborne = true;
	assert(mode.step(s).result == R::Brake);
	assert(mode.step(s).target(0) == 13.);
	s.airborne = false;
	d = mode.step(s);
	assert(d.result == R::RequestDisarm && !d.apply(xy, z, t));
	assert(!mode.descending() && mode.step(s).result == R::Invalid);

	assert(mode.enter(true, true));
	s.enabled = false;
	assert(mode.step(s).result == R::WaitPosition);
	s.enabled = true;
	assert(mode.step(s).result == R::Invalid);
	assert(mode.enter(true, true));
	s.range = NAN;
	assert(mode.step(s).result == R::Invalid);
	s.range = INFINITY;
	assert(mode.step(s).result == R::Invalid);
	assert(Land::velocity(1000.) == -50. && Land::velocity(1700.) == -350.);
	assert(Land::velocity(1200., 75.f) == -100.);
	assert(std::isnan(Land::velocity(NAN)) && std::isnan(Land::velocity(100., 401.f)));
}
