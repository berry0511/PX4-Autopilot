#include "../OffboardMode.hpp"
#include <cassert>

int main()
{
	using Mode = kty::OffboardMode;
	using Yaw = kty::AngleTracker::YawCommand;
	Mode m;
	Mode::State s{};
	Mode::Output o{};
	Mode::Event e{};
	kty::QuadRateLoop loop;
	kty::QuadRateLoop::AngleTarget a{};
	kty::HorizontalControl::Input xy{};
	kty::HeightControl::Input z{};
	assert(loop.reset(true) && !std::isfinite(loop.yawTrackError()));
	m.enter(0);
	s.position_ready = true;
	e.command = 115;
	e.params[0] = 180.;
	assert(m.step(20000, s, e, o) && o.started && o.control.lock_z && o.control.lock_xy);
	o.apply(z, a, xy);
	assert(a.yaw_command == Yaw::Absolute && fabs(a.angles(2) + M_PI_2) < 1e-12);
	s.yaw_track_error = .01;
	assert(m.step(40000, s, e, o) && !o.started && o.yaw == Yaw::Continue && o.result == Mode::Result::Processing);
	s.yaw_track_error = .00999;
	assert(m.step(60000, s, {}, o) && o.result == Mode::Result::Finished);
	e.params[2] = 1.;
	e.params[3] = 1.;
	assert(m.step(80000, s, e, o) && o.yaw == Yaw::Relative && fabs(o.angle + 1.) < 1e-12);
	s.yaw_track_error = NAN;
	assert(m.step(100000, s, {}, o) && o.result == Mode::Result::InvalidYaw);
	e.params[2] = -1.;
	assert(m.step(120000, s, e, o) && fabs(o.angle - 1.) < 1e-12);
	s.yaw_track_error = kty::AngleTracker::trackError(0., M_PI);
	assert(m.step(140000, s, {}, o) && o.result == Mode::Result::Processing);
	s.yaw_track_error = kty::AngleTracker::trackError(0., M_PI + .01);
	assert(s.yaw_track_error < -3.);
	assert(m.step(160000, s, {}, o) && o.result == Mode::Result::Finished);
	s.position_ready = false;
	assert(m.step(180000, s, e, o) && o.result == Mode::Result::NoPosition && o.yaw == Yaw::Continue);
}
