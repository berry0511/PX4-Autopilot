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
}
