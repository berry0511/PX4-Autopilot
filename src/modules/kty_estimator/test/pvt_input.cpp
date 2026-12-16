#include "../PvtInput.hpp"
#include <cassert>

struct Packet {
	uint64_t timestamp{100}, receiver_epoch{1};
	uint32_t device_id{42};
	bool has_pvt{true};
	uint8_t fix_type{3}, flags{131}, num_sv{5};
	uint32_t h_acc_mm{800}, v_acc_mm{2500};
	int32_t latitude_e7{}, longitude_e7{}, altitude_msl_mm{10000}, velocity_ned_mm_s[3]{100, -200, 300};
};

int main()
{
	kty::PvtInput s{};
	s.device = 42;
	Packet p{};
	auto feed = [&](uint64_t t) {
		p.timestamp = t;
		s.observe(p, t, 100, false, false);
	};
	feed(99);
	assert(!s.receipt);
	feed(100);
	assert(!s.state.seeded && !s.result.xyz && s.result.alt == 0.);
	p.v_acc_mm = 249;
	feed(1000100);
	assert(s.state.seeded && s.result.precise && !s.result.xyz && s.result.alt == 1000.);
	feed(3000100);
	assert(!s.result.available && s.result.xyz);
	feed(3000101);
	assert(s.result.available && s.result.east == -20. && s.result.north == 10. && s.result.up == -30.);
	p.flags = 0;
	feed(3000101);
	feed(3000100);
	p.device_id = 43;
	feed(3000102);
	p.device_id = 42;
	s.observe(p, 3000101, 100, false, false);
	assert(s.result.available);
	s.expire(5000101);
	assert(s.result.available);
	s.expire(5000102);
	assert(!s.result.available && !s.state.seeded);
	p.flags = 131;
	feed(6000000);
	assert(!s.result.available);
	p.has_pvt = false;
	feed(6000000);
	p.has_pvt = true;
	feed(6000001);
	assert(s.closed && !s.state.last);
	p.receiver_epoch = 6000001;
	feed(6000002);
	assert(!s.closed && s.state.last == 6000002 && !s.result.available);
	p.receiver_epoch = 1;
	p.has_pvt = false;
	feed(6000003);
	assert(!s.closed);
	s.resetTracking();
	assert(!s.state.last && s.receipt == 6000002);
}
