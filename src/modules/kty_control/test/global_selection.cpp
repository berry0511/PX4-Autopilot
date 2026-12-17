#include <initializer_list>
#include "../HomeReference.hpp"
#include "GlobalTarget.hpp"
#include <cassert>

int main()
{
	using namespace kty;
	using G = GlobalSelection;
	G::Slot slots[G::count]{};
	for (unsigned i : {1U, 6U, 7U, 8U}) {
		auto &s = slots[i];
		s.global = i != 1;
		s.xy = i != 8;
		s.z = i != 6;
		s.lt_health = {3., 4., 1.};
		s.xy_trust = s.z_trust = i == 7 ? 50. : 1.;
		s.map.initialized = true;
		s.offset = {10. * i, 20. * i, 30. * i};
	}

	auto best = G::select(slots);
	assert(best.xy.index == 6 && best.z.index == 8 && best.xyz.index == 7);
	HomeReference home;
	HomeReference::Sensor sensors[16]{};
	HomeReference::Input in{};
	in.useGlobal(best, {-60., -120.});
	auto snapshot = home.update(in, sensors);
	assert(snapshot.global_updated && snapshot.lat_lon.norm() < 1e-9);
	GlobalTarget::Reference ref{};
	ref.useGlobal(best);
	mavlink_set_position_target_global_int_t p{};
	p.coordinate_frame = MAV_FRAME_GLOBAL_INT;
	p.alt = 4.f;
	HeightControl::Input z{};
	HorizontalControl::Input xy{};
	QuadRateLoop::AngleTarget yaw{};
	OffboardTimeout::Refresh groups{};
	auto decode = [&]() { return GlobalTarget::decode(p, ref, z, yaw, xy, groups); };
	assert(decode() == GlobalTarget::Result::Ready);
	assert(fabs(z.goal - 160.) < 1e-9 && fabs(xy.goal(0) + 70.) < 1e-9 && fabs(xy.goal(1) + 140.) < 1e-9);
	slots[7].global = false;
	best = G::select(slots);
	assert(best.xyz.index < 0 && best.xy.index == 6 && best.z.index == 8);
	ref.useGlobal(best);
	assert(decode() == GlobalTarget::Result::MissingReference && !groups.z && !groups.xy);
	slots[7] = slots[6];
	assert(G::select(slots).xy.index == 6);
	slots[6].xy_trust = NAN;
	assert(G::select(slots).xy.index == 7);
	slots[7].xy_trust = 99999994.;
	assert(G::select(slots).xy.index < 0);
}
