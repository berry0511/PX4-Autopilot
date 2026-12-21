#include "../PvtLever.hpp"
#include <cassert>
int main()
{
	kty::PvtLever arm{};
	arm.forward = 10;
	arm.left = 20;
	arm.up = 30;
	kty::GyroHistory h{};
	kty::PvtInput p{};
	p.epoch = 100;
	p.result.available = true;
	p.local.interval = .1;
	auto feed = [&](uint64_t time, bool gap = false) {
		p.state.last = time;
		arm.update(p, h, {}, time - 1, gap);
	};
	feed(110);
	assert(!arm.stamp);
	h.push(115, {});
	h.push(120, {});
	feed(125);
	assert(!arm.ready && arm.gyro_stamp == 120);
	h.push(130, {});
	h.push(140, {0.f, 0.f, 0.f, 1.f});
	feed(135);
	assert(arm.ready && arm.gyro_stamp == 120 && arm.velocity.norm() == 0.);
	assert(arm.position(0) == 20 && arm.position(1) == -10 && arm.position(2) == -30);
	feed(140);
	assert(arm.ready && arm.gyro_stamp == 140 && arm.velocity(0) == -400 && arm.velocity(1) == 200);
	feed(145, true);
	assert(!arm.ready);
	feed(150);
	assert(arm.ready);
	p.epoch = 155;
	feed(160);
	assert(!arm.ready);
	p.result.available = false;
	feed(170);
	assert(!arm.ready);
	p.result.available = true;
	feed(180);
	assert(arm.ready);
	arm.update(p, h, {}, 181, false);
	assert(!arm.ready && !arm.stamp);
	h.reset();
	feed(190);
	assert(!arm.ready && !arm.stamp);
}
