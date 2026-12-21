#include "../DaoInput.hpp"
#include <initializer_list>
#include <cassert>

struct Packet {
	uint64_t receiver_epoch{10}, timestamp{100}, pvt_timestamp{100}, latest_pvt_timestamp{};
	uint32_t device_id{42}, accuracy_ne[2]{123, 321};
	int32_t position_cm[3]{101, -21, 7};
	uint8_t pvt_fix_type{3}, pvt_flags{131};
	bool has_relative{true};
};

int main()
{
	kty::DaoInput slot{42, 6, 8, 0, .1f};
	Packet s;
	auto send = [&]() { s.latest_pvt_timestamp = s.pvt_timestamp; slot.observe(s, s.timestamp, 50); };
	slot.left = 7.99f;
	send();
	assert(!slot.available);
	slot.left = 8;
	send();
	assert(slot.available && slot.east_cm == -21 && slot.north_cm == 101 && slot.up_cm == -7);
	s.pvt_flags = 129;
	for (uint64_t dt : {1500000ULL, 1500001ULL, 2000000ULL, 2000001ULL}) {
		s.timestamp = s.pvt_timestamp = 100 + dt;
		send();
		assert(slot.available == (dt <= 1500000));
		assert(slot.stamp == (dt <= 2000000 ? 100 : s.timestamp));
	}

	s.pvt_flags = 131;
	s.timestamp++;
	send();
	assert(slot.available);
	s.timestamp = s.pvt_timestamp + 2000000;
	send();
	assert(slot.available);
	s.timestamp++;
	send();
	assert(!slot.available);
	s.receiver_epoch = s.pvt_timestamp = ++s.timestamp;
	send();
	assert(slot.available);
	s.has_relative = false;
	send();
	s.has_relative = true;
	++s.timestamp;
	send();
	assert(!slot.available);
	s.receiver_epoch--;
	send();
	assert(!slot.available);
	s.receiver_epoch = s.pvt_timestamp = ++s.timestamp;
	s.device_id++;
	send();
	assert(!slot.available);
	s.device_id--;
	send();
	assert(slot.available);

	const auto original = slot.stamp;
	for (unsigned i = 1; i <= 30; ++i) {
		s.latest_pvt_timestamp = original + i * 100000ULL;
		slot.observe(s, s.latest_pvt_timestamp, 50);
		assert(slot.pvt == s.latest_pvt_timestamp && slot.stamp == original);
		assert(slot.available == (i <= 15));
	}

	s.timestamp = s.pvt_timestamp = s.latest_pvt_timestamp + 1;
	send();
	assert(slot.available && slot.stamp == s.timestamp);
	slot.expire(s.pvt_timestamp + 2000001);
	assert(!slot.available && !slot.pvt);
}
