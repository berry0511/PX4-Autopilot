#include "GlobalTarget.hpp"
#include <cassert>

int main()
{
	using G = kty::GlobalTarget;
	using R = G::Result;
	G::Reference ref{};
	kty::HeightControl::Input z{};
	kty::HorizontalControl::Input xy{};
	kty::QuadRateLoop::AngleTarget a{};
	kty::OffboardTimeout::Refresh r{};
	mavlink_set_position_target_global_int_t p{};
	auto decode = [&]() { return G::decode(p, ref, z, a, xy, r); };
	p.coordinate_frame = MAV_FRAME_GLOBAL_INT;
	p.lat_int = 600000000;
	p.lon_int = -1799999900;
	p.alt = 105.f;
	p.vz = 2.f;
	p.vx = 3.f;
	p.vy = 4.f;
	z.goal = 42.;
	assert(decode() == R::MissingReference);
	ref.vertical_offset = 10000.;
	assert(decode() == R::MissingReference && !r.z && !r.xy && !r.yaw && fabs(z.goal - 42.) < 1e-9);
	kty::PvtInput::Result origin{};
	origin.available = true;
	origin.lat = 60.;
	origin.lon = 179.99999;
	ref.map.update(origin, 0, 0, true);
	ref.horizontal_offset = {10., 25.};
	assert(decode() == R::Ready && r.xy && r.z && r.yaw);
	assert(fabs(xy.goal(0) - 101.2) < .02 && fabs(xy.goal(1) + 25.) < 1e-7);
	assert(fabs(z.goal - 500.) < 1e-9 && fabs(z.feed_velocity + 200.) < 1e-9);
	assert(fabs(xy.feed_velocity(0) - 400.) < 1e-9 && fabs(xy.feed_velocity(1) - 300.) < 1e-9);
	p.coordinate_frame = MAV_FRAME_GLOBAL_RELATIVE_ALT;
	assert(decode() == R::MissingReference);
	ref.home_z = -125.;
	assert(decode() == R::Ready && fabs(z.goal - 10375.) < 1e-9);
	p.coordinate_frame = MAV_FRAME_GLOBAL_TERRAIN_ALT_INT;
	assert(decode() == R::TerrainConflict && !r.z);
	p.coordinate_frame = MAV_FRAME_GLOBAL;
	p.lon_int = 1800000001;
	assert(decode() == R::InvalidCoordinate && !r.xy);
	ref = {};
	p.alt = NAN;
	p.type_mask = 7;
	assert(decode() == R::Ready && r.z && r.xy);
	p.type_mask = 7 | POSITION_TARGET_TYPEMASK_AY_IGNORE;
	p.afy = 1.f;
	assert(decode() == R::MaskConflict && !r.yaw);
}
