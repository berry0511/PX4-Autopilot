#include "LocalTarget.hpp"
#include <cassert>

int main()
{
	using T = kty::LocalTarget;
	using R = T::Result;
	kty::HeightControl::Input z{};
	kty::QuadRateLoop::AngleTarget a{};
	kty::HorizontalControl::Input xy{};
	kty::OffboardTimeout::Refresh r{};
	mavlink_set_position_target_local_ned_t p{};
	auto decode = [&]() { return T::decode(p, z, a, xy, r); };
	assert(decode() == R::Unsupported);
	p.coordinate_frame = MAV_FRAME_LOCAL_NED;
	p.x = 1;
	p.y = -2;
	p.z = 3;
	p.afy = 4;
	p.yaw_rate = .5f;
	assert(decode() == R::Ready && r.xy && r.z && r.yaw);
	assert(xy.goal(0) == -200 && xy.goal(1) == 100 && xy.feed_acceleration(0) == 400);
	assert(z.goal == -300 && a.angles(2) == M_PI_2 && a.yaw_reference.rate == -.5);
	p.type_mask = POSITION_TARGET_TYPEMASK_AY_IGNORE;
	p.z = 8;
	assert(decode() == R::MaskConflict && !r.xy && !r.z && !r.yaw && z.goal == -300);
	p.afy = NAN;
	assert(decode() == R::MaskConflict);
	p.type_mask = 0;
	assert(decode() == R::Nonfinite && z.goal == -300);
	p.type_mask = POSITION_TARGET_TYPEMASK_FORCE_SET;
	assert(decode() == R::Force);
	p.type_mask = POSITION_TARGET_TYPEMASK_VX_IGNORE | POSITION_TARGET_TYPEMASK_YAW_IGNORE;
	p.coordinate_frame = MAV_FRAME_LOCAL_ENU;
	assert(decode() == R::Ready && xy.feed_acceleration.norm() == 0. && z.goal == 800);
	assert(a.yaw_command == T::Yaw::Rate && a.angles(2) == -.5);
	p.type_mask = 0x0dff;
	z.command = T::Z::Lock;
	assert(decode() == R::Ready && !r.xy && !r.z && !r.yaw && z.command == T::Z::Lock);
}
