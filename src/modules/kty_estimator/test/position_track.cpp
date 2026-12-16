#include "../PositionTrack.hpp"
#include <cassert>

int main()
{
	kty::PositionTrack t{};
	uint64_t now = 1000000;
	auto step = [&](uint64_t stamp, bool xyz = true, uint64_t epoch = 1) {
		t.step(now, .004, .5, epoch, stamp, xyz, .15, {double(stamp), 0., double(stamp)});
		now += 4000;
	};
	step(10);
	step(10);
	assert(!t.count && !t.group);
	step(11);
	step(12);
	step(13);
	assert(t.count == 3 && !t.group);
	step(13);
	assert(t.group == 3 && t.acceleration.norm() < 1.e-12);
	step(14);
	assert(t.td.third(2) > 0.);
	step(14, false);
	assert(!t.count && !t.group && t.td.third.norm() < 1.e-12);
	for (int i = 15; i < 24; ++i) { step(i, false); }
	assert(t.group == 2 && t.td.value(0) > 0. && std::fabs(t.td.value(2)) < 1.e-12);
	step(24, false, 20);
	assert(!t.count && !t.group);
	step(0);
	assert(!t.epoch);
}
