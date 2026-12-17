#include "../HomeReference.hpp"
#include "GlobalTarget.hpp"
#include <cassert>

int main()
{
	using namespace kty;
	using H = kty::HomeReference;
	H h;
	H::Input in{};
	H::Sensor s[H::count]{};
	in.enabled = true;
	assert(!std::isfinite(h.update(in, s).z));
	in.enabled = false;
	in.local_z = 123.;
	in.yaw = .4;
	in.healthy_xy = in.global_xy = in.map.initialized = true;
	in.map.lon0 = M_PI;
	in.offset = {100., 25.};
	s[0] = {true, 0, 18, 1300., 5.};
	s[1] = {true, 1, 101, -80., 10.};
	const auto &home = h.update(in, s);
	assert(home.global_updated && home.lat_lon(1) < -179. && home.local_valid);
	assert(h.relative(s).slot == 0);
	in.global_xy = false;
	h.update(in, s);
	assert(home.global_stored && !home.global_updated);
	s[0].trust = 40.;
	s[1].trust = 5.;
	s[0].z += 170.;
	s[1].z += 190.;
	assert(h.relative(s).slot == 0);
	s[1].trust = 4.;
	assert(h.relative(s).slot == 1 && fabs(h.relative(s).height - 190.) < 1e-9);
	in.enabled = in.ready = true;
	in.local_z = 900.;
	in.yaw = 1.;
	h.update(in, s);
	assert(home.local_valid && fabs(home.z - 123.) < 1e-9 && fabs(home.yaw - .4) < 1e-9);
	in.ready = false;
	assert(!h.update(in, s).local_valid);
	in.ready = true;
	assert(!h.update(in, s).local_valid);
	GlobalTarget::Reference ref{};
	ref.home_z = home.z;
	mavlink_set_position_target_global_int_t p{};
	p.coordinate_frame = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT;
	p.type_mask = 3;
	p.alt = 5.f;
	HeightControl::Input z{};
	QuadRateLoop::AngleTarget a{};
	HorizontalControl::Input xy{};
	OffboardTimeout::Refresh groups{};
	assert(GlobalTarget::decode(p, ref, z, a, xy, groups) == GlobalTarget::Result::Ready);
	assert(fabs(z.goal - 623.) < 1e-9);
	in.enabled = false;
	in.global_xy = true;
	in.map.lat0 = M_PI_2;
	assert(h.update(in, s).local_valid && !home.global_updated && fabs(home.z - 900.) < 1e-9);
	s[0].type = 2;
	s[1].trust = NAN;
	assert(h.relative(s).slot < 0);
	h = {};
	assert(h.relative(s).slot < 0 && !h.update({}, s).global_stored);
}
