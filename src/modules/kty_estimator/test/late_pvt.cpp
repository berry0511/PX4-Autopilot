#include "../PvtLever.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

int main()
{
	using Arm = kty::PvtLever;
	const uint64_t t = 124826144, latest = 124826198;
	// Clipped IMU and tail advance the last tick, not the tilt solution.
	using Snapshot = Arm::PriorAlignment;
	assert(!Snapshot::canStore(1000, 1000, 1, true));
	assert(!Snapshot::canStore(1000, 2500, 1, true));
	assert(!Snapshot::canStore(1000, 4000, 1, false));
	assert(!Snapshot::canStore(5500, 5500, 6000, false));
	assert(Snapshot::canStore(5500, 5500, 1, false));
	Arm::PriorAlignment prev{latest - 1497, {}};
	assert(prev.usable(t, latest, false));
	assert(!prev.usable(t, latest, true));
	assert(!prev.usable(latest, latest, false));
	assert(!prev.usable(prev.sample - 1, latest, false));
	for (uint64_t dt : {19999ULL, 20000ULL, 20001ULL, 40000ULL}) {
		assert(prev.usable(t, prev.sample + dt, false));
		assert(!prev.usable(t, prev.sample + dt, true));
	}
	assert(!Arm::PriorAlignment{}.usable(t, latest, false));
	kty::GyroHistory h{};
	Arm old{}, current{};
	current.forward = old.forward = -8.f;
	kty::PvtInput slot{};
	slot.result.available = true;
	slot.local.interval = .1;
	slot.epoch = 1;
	for (int i = -2; i < 3; ++i) {
		const uint64_t now = t + i * 100000;
		h.push(now - 2000, {});
		h.push(now - 1000, {});
		slot.state.last = now;
		const uint64_t at = i == 0 ? latest : now - 100;
		old.update(slot, h, {}, at, false);
		current.update(slot, h, {}, prev.usable(now, at, false) ? prev.sample : at, false);
		assert(old.ready == (i == -1 || i == 2));
		assert(current.ready == (i >= -1) && current.gyro_stamp <= now);
		printf("sample %d old %d new %d\n", i, old.ready, current.ready);
	}
}
