#include <initializer_list>
#include "../DirectLand.hpp"
#include <cassert>
#include "../../flight_mode_manager/tasks/FlightTask/LandingSpeed.hpp"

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
	Land::Input s{true, true, true, true, false, {12., -31.}, 3.5};
	Land::XY::Input xy{};
	Land::Z::Input z{};
	kty::QuadRateLoop::AngleTarget t{};

	// Live SITL guidance does not turn the MAX ground flag into a disarm command.
	assert(mode.enter(true, true));
	assert(mode.guide(s).result == R::Brake);
	s.airborne = false;
	assert(mode.guide(s).result == R::Descend);
	s.airborne = true;
	assert(mode.guide(s).result == R::Descend);
	assert(mode.enter(true, true));
	assert(mode.guide(s).result == R::Brake);

	assert(!mode.enter(false, true));
	assert(!mode.enter(true, false));

	assert(mode.step(s).result == R::Invalid);
	assert(mode.enter(true, true));
	assert(mode.step(s).apply(xy, z, t));
	assert(xy.command == Land::XY::Command::Lock && z.command == Land::Z::Command::Lock);
	s.down_speed = .5;
	assert(mode.step(s).speed == -50.);

	assert(mode.enter(true, true));
	s.z_hold = false;
	assert(mode.step(s).result == R::Brake && !mode.descending());
	s.z_hold = true;
	assert(mode.step(s).result == R::Brake && mode.descending());
	s.down_speed = 3.5;
	s.xy(0) += 1.;
	auto d = mode.step(s);
	assert(d.result == R::Descend && d.speed == -350. && d.target(0) == 12.);
	xy.feed_velocity(0) = 40.;
	xy.feed_acceleration(1) = 10.;
	assert(d.apply(xy, z, t));
	assert(xy.command == Land::XY::Command::OffboardPosition && xy.goal(1) == -31.);
	assert(xy.feed_velocity.norm() == 0. && xy.feed_acceleration.norm() == 0.);
	assert(z.command == Land::Z::Command::Velocity && z.goal == -350. && t.yaw_command == Land::Yaw::Lock);

	s.down_speed = 2.;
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
	s.down_speed = NAN;
	assert(mode.step(s).result == R::Invalid);
	s.down_speed = INFINITY;
	assert(mode.step(s).result == R::Invalid);
	for (double bad : {0., -1., 4.01, double(INFINITY), double(NAN)}) {
		assert(mode.enter(true, true));
		s.down_speed = bad;
		assert(mode.step(s).result == R::Invalid);
	}

	using namespace flight_task;
	assert(distanceToGround(NAN, -12.f, false, NAN) == 12.f);
	assert(distanceToGround(NAN, -12.f, true, -4.f) == 8.f);
	assert(distanceToGround(.5f, -12.f, true, -4.f) == .5f);
	auto speed = [](float height, float bottom = NAN) {
		return landingSpeed(height, bottom, 10.f, 5.f, 1.f, .7f, 1.5f, .3f);
	};
	assert(speed(0.f) == .7f && speed(5.f) == .7f && speed(10.f) == 1.5f && speed(50.f) == 1.5f);
	assert(fabsf(speed(7.5f) - 1.1f) < 1.e-6f);
	assert(speed(1.f, 1.f) == .3f && speed(1.01f, 1.01f) == .7f);
}
