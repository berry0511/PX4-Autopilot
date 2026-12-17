#include "../OffboardTimeout.hpp"
#include <cassert>

int main()
{
	using Timer = kty::OffboardTimeout;
	Timer timer;
	Timer::Decision d{};
	kty::HeightControl::Input z{};
	kty::QuadRateLoop::AngleTarget angles{};
	kty::HorizontalControl::Input xy{};
	assert(!timer.step(0, false, {}, d));
	timer.enter(0);
	assert(timer.step(1000000, false, {false, true, false}, d));
	assert(!d.lock_z && !d.lock_xy && !d.lock_yaw);
	assert(timer.step(1000001, false, {}, d));
	assert(d.lock_z && d.lock_xy && !d.lock_yaw);
	assert(timer.step(2000000, false, {}, d) && !d.request_rtl);
	assert(timer.step(2000001, false, {true, true, true}, d) && d.request_rtl);
	d.apply(z, angles, xy);
	assert(z.command == kty::HeightControl::Command::Lock);
	assert(xy.command == kty::HorizontalControl::Command::Lock);
	assert(angles.yaw_command == kty::AngleTracker::YawCommand::Lock);
	assert(!timer.step(2000002, false, {}, d));
	timer.enter(0);
	assert(timer.step(3000000, true, {true, false, false}, d));
	assert(d.lock_z && d.lock_yaw && d.lock_xy && !d.request_rtl);
	assert(timer.step(3000001, false, {}, d));
	assert(!d.lock_z && d.lock_xy && d.lock_yaw && !d.request_rtl);
	assert(!timer.step(0, false, {}, d));
	assert(!timer.step(3000002, true, {}, d));

	Timer::Receiver rc{};
	rc.available = true;
	rc.inhibit_takeover = true;
	timer.enter(3000000);
	const Timer::Refresh packet{true, true, true};
	assert(timer.stepReceiver(4499999, rc, packet, d) && d.manual && d.lock_z && d.lock_yaw && d.lock_xy);
	assert(timer.stepReceiver(4500000, rc, packet, d) && !d.manual && d.lock_z && d.lock_yaw && d.lock_xy);
	rc.yaw = 100.f;
	assert(timer.stepReceiver(4520000, rc, {}, d) && !d.manual && !d.lock_yaw);
	rc.inhibit_takeover = false;
	rc.throttle = 0.f;
	rc.pitch = 100.f;
	rc.roll = 100.f;
	assert(timer.stepReceiver(4540000, rc, packet, d) && d.manual);
	d.apply(z, angles, xy);
	assert(z.command == kty::HeightControl::Command::Velocity && fabs(z.goal + 360.) < 1e-8);
	assert(angles.yaw_command == kty::AngleTracker::YawCommand::Rate && fabs(angles.angles(2) + 80. * M_PI / 180.) < 1e-8);
	assert(xy.command == kty::HorizontalControl::Command::Velocity && fabs(xy.goal.norm() - 1500.) < 1e-8);
	rc = {};
	assert(timer.stepReceiver(4560000, rc, packet, d) && d.request_rtl);
	timer.enter(5000000);
	assert(timer.stepReceiver(5020000, rc, packet, d) && !d.manual);
	rc.available = true;
	rc.yaw = 45.f;
	rc.pitch = 55.f;
	assert(timer.stepReceiver(5040000, rc, {}, d) && !d.manual);
	rc.pitch = NAN;
	assert(!timer.stepReceiver(5060000, rc, {}, d));
	rc.pitch = 50.f;
	assert(!timer.stepReceiver(5080000, rc, {}, d));
}
