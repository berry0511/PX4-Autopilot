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
	using P = kty::PvtInput;
	assert(P::freshFlight(100, 101, 100, 100, 100 + kty::Timing::pair_age_us));
	assert(!P::freshFlight(100, 101, 100, 100, 101 + kty::Timing::pair_age_us));
	assert(!P::freshFlight(0, 101, 100, 100, 101));
	assert(!P::freshFlight(100, 101, 101, 101, 102));
	assert(!P::freshFlight(100, 101, 1, 99, 102));
	assert(!P::freshFlight(100, 103, 1, 101, 102));
	assert(!P::freshFlight(100, 99, 1, 101, 102));
	assert(!P::freshFlight(100, 101, 1, 103, 102));

	// Only retention of an ordinary receiver changes with MAX flight state.
	auto retain = [](unsigned mm, bool mobile, bool airborne, bool valid = true) {
		P::Receiver r{};
		r.valid = valid;
		Packet pack{};
		pack.h_acc_mm = mm;
		return r.sample(pack, 100, mobile, airborne).available;
	};
	assert(retain(3500, false, false) && !retain(3501, false, false));
	assert(retain(15000, false, true) && !retain(15001, false, true));
	assert(!retain(3501, true, true) && !retain(3501, false, true, false));

	// The publication gap can be shorter than the sample gap. The
	// receiver keeps the same map, but a six-metre jump must requalify.
	for (int jump = 0; jump < 2; ++jump) {
		P delayed{};
		delayed.device = 42;
		Packet report{};
		report.flags = 1;
		report.velocity_ned_mm_s[0] = report.velocity_ned_mm_s[1] = 0;

		for (uint64_t stamp = 100000; stamp <= 4000000; stamp += 100000) {
			report.timestamp = stamp + 100000;
			delayed.observe(report, report.timestamp, 1, false, false, stamp);
		}

		assert(delayed.result.available && delayed.local.initialized);
		report.timestamp = 4300000;
		report.latitude_e7 = jump ? 540 : 0;
		delayed.observe(report, report.timestamp, 1, false, false, report.timestamp);
		assert(delayed.local.initialized && delayed.result.available == !jump);
	}

	P sim{};
	sim.device = 42;
	Packet fix{};
	fix.timestamp = 1200000;
	sim.observe(fix, 1200000, 1, false, false, 1000000);
	assert(!sim.fresh(1199999) && sim.fresh(1250000) && !sim.fresh(1250001));
	assert(!sim.fresh(1400000)); // 200 ms to publication + 200 ms in queue
	fix.timestamp += 100000;
	sim.observe(fix, 1300000, 1, false, false);
	assert(sim.fresh(1550000) && !sim.fresh(1550001));
	sim.local.interval = .1;
	sim.delay = P::simulationDelay(100000, 100000);
	assert(fabs(sim.targetDelay() - .05) < 1.e-9);
	sim.delay = P::simulationDelay(100000, 107500);
	assert(fabs(sim.targetDelay() - .0575) < 1.e-9);
	sim.delay = P::simulationDelay(0, 3000000);
	assert(fabs(sim.targetDelay() - .05) < 1.e-9);
	assert(!std::isfinite(P::simulationDelay(100001, 100000)));
	assert(!std::isfinite(P::simulationDelay(0, 0)));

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
	p.longitude_e7 = 1799999990;
	feed(3000101);
	assert(s.local.initialized && s.local.east == 0. && s.local.changed == 3000101);
	assert(s.local.interval == 1.e-6 && s.targetDelay() == double(0.1f) + 0.5e-6);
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
	p.receiver_epoch = 7000000;
	p.has_pvt = true;
	feed(7100000);
	feed(9100000);
	feed(10100001);
	assert(s.local.initialized && s.local.east == 0.);
	p.flags = 0;
	p.longitude_e7 = -1799999990;
	feed(10200000);
	assert(!s.result.available && s.local.initialized && s.local.east == 0.);
	p.flags = 131;
	feed(10300000);
	feed(12300000);
	feed(13300001);
	assert(s.result.available && s.local.east > 22.2 && s.local.east < 22.3);
	s.expire(15300002);
	assert(!s.local.initialized && !s.result.available);
	p.longitude_e7 = 1800000001;
	feed(16000000);
	assert(!s.state.last && !s.local.initialized);

	// A rejected N10 fix must not seed altitude or inject sentinel velocity.
	p = Packet{};
	p.receiver_epoch = 17000000;
	p.fix_type = p.flags = 0;
	p.altitude_msl_mm = INT32_MIN;
	p.velocity_ned_mm_s[2] = INT32_MIN;
	p.v_acc_mm = 200;
	feed(17000000);
	assert(!s.state.seeded && !s.state.last && !s.result.available);
	p.fix_type = 3;
	p.flags = 1;
	p.altitude_msl_mm = 45320;
	p.velocity_ned_mm_s[2] = 0;
	feed(17200000);
	feed(19200000);
	feed(20400000);
	assert(s.result.available && s.result.xyz && s.result.alt == 4532.);
	for (int n = 0; n < 4; ++n) {
		auto xyz = s;
		auto packet = p;
		packet.timestamp = 20500000;
		packet.v_acc_mm = 900;
		if (n == 0) { packet.v_acc_mm = UINT32_MAX; }
		if (n == 1) { packet.v_acc_mm = 0; }
		if (n == 2) { packet.altitude_msl_mm = INT32_MIN; }
		if (n == 3) { packet.velocity_ned_mm_s[2] = INT32_MIN; }
		xyz.observe(packet, packet.timestamp, 1, false, true, 0, true);
		assert(xyz.result.available && !xyz.result.xyz && !xyz.state.seeded && xyz.local.initialized);
		assert(!xyz.result.precise && xyz.state.prev == 0.);
		packet = p;
		packet.v_acc_mm = 900;
		packet.timestamp = 20600000;
		xyz.observe(packet, packet.timestamp, 1, false, true, 0, true);
		assert(xyz.result.available && xyz.result.xyz && xyz.result.alt == 4532.);
		assert(xyz.result.xy == 150. && xyz.result.z == 150.);
	}

	// A short outage does not expire the receiver. An isolated six-metre
	// jump cannot establish a new translation or reset vertical history.
	p.latitude_e7 = 540;
	feed(20700000);
	assert(!s.result.available && s.state.seeded && s.state.last == 20400000);
	p.latitude_e7 = 0;
	feed(20800000);
	assert(!s.result.available);
	feed(22800000);
	feed(23800001);
	assert(s.result.available && fabs(s.local.north) < .01);
	p.fix_type = p.flags = 0;
	p.velocity_ned_mm_s[2] = INT32_MIN;
	feed(23900000);
	assert(!s.state.seeded && !s.state.last && !s.result.available);
}
