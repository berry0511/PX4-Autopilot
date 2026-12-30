#include "../KtyN10.hpp"
#include <uORB/topics/sensor_gps.h>
#include <uORB/topics/kty_gnss_pvt.h>
#include <cassert>
#include <cstdio>

int main()
{
	kty::N10Pvt p{};
	p.iTOW = 604799900;
	p.fixType = 3;
	p.numSV = 10;
	p.pDOP = 147;
	p.flags = 1;
	p.vAcc = p.hAcc = 500;
	p.sAcc = 120;
	p.velD = -1245;
	p.hMSL = 123456;
	uint8_t frame[100] = {0xac, 0x62, 1, 7, 92};
	memcpy(frame + 6, &p, 92);

	for (unsigned i = 2; i < 98; ++i) {
		frame[98] += frame[i];
		frame[99] += frame[98];
	}

	for (unsigned test = 0; test < 900; ++test) {
		kty::N10Parser parser;
		kty::N10Pvt out{};
		const unsigned n = test < 800 ? 100 : test - 800;

		for (unsigned i = 0; i < n; ++i) {
			const uint8_t mask = test < 800 && i == test / 8 ? 1u << (test % 8) : 0;
			assert(!parser.push(frame[i] ^ mask, out));
		}

		for (unsigned i = 0; i < 100; ++i) {
			assert(parser.push(frame[i], out) == (i == 99));
		}

		assert(!memcmp(&p, &out, 92));
	}

	kty::N10Parser parser;
	sensor_gps_s g{};
	assert(parser.report(p, 100, g) && g.fix_type == 3 && g.vel_ned_valid);
	assert(fabs(g.altitude_msl_m - 123.456) < 1.e-8 && fabs(g.vel_d_m_s + 1.245) < 1.e-5);
	kty_gnss_pvt_s raw{};
	parser.observation(p, g.vel_ned_valid, raw);
	assert(isnan(g.hdop) && isnan(g.vdop) && raw.pdop_raw == 147);
	assert(fabsf(g.eph - .5f) < 1.e-6f && fabsf(g.epv - .5f) < 1.e-6f);
	assert(raw.has_pvt && raw.fix_type == 3 && raw.flags == 1 && raw.velocity_ned_mm_s[2] == -1245);
	assert(raw.altitude_msl_mm == 123456 && raw.itow_ms == 604799900);
	assert(!parser.report(p, 101, g));
	p.iTOW = 0;
	assert(parser.report(p, 102, g));
	p.iTOW = 604799900;
	assert(!parser.report(p, 103, g));
	p.iTOW = 604800000;
	assert(!parser.report(p, 104, g));
	for (int n = 0; n < 4; ++n) {
		auto v = p;
		v.iTOW = 500;
		if (n == 0) { v.vAcc = 0; }
		if (n == 1) { v.hMSL = INT32_MIN; }
		if (n == 2) { v.velD = INT32_MIN; }
		if (n == 3) { v.height = INT32_MIN; }
		kty::N10Parser check;
		assert(check.report(v, 104, g) && !g.vel_ned_valid && !g.fix_type);
		check.observation(v, g.vel_ned_valid, raw);
		assert(raw.fix_type == 3 && (raw.flags & 1));
	}

	p.iTOW = 100;
	p.hAcc = UINT32_MAX;
	assert(parser.report(p, 105, g) && !g.vel_ned_valid && g.fix_type == 0);
	parser.observation(p, g.vel_ned_valid, raw);
	assert(raw.pdop_raw == UINT16_MAX);
	assert(raw.has_pvt && !raw.flags && !raw.fix_type);
	parser = {};
	parser.beginBatch(100);
	for (int i = 0; i < 50; ++i) { assert(!parser.push(frame[i], p)); }
	parser.beginBatch(450000);
	assert(!parser.timedOut(2000100) && parser.timedOut(2000101));
	parser = {};
	parser.beginBatch(2000101);
	for (int i = 50; i < 100; ++i) { assert(!parser.push(frame[i], p)); }
	for (int i = 0; i < 100; ++i) { assert(parser.push(frame[i], p) == (i == 99)); }
	assert(parser.report(p, 2000300, g));
	assert(!parser.timedOut(4000101) && parser.timedOut(4000102));
	// A rejected time of week still distinguishes a live link from silence.
	parser.beginBatch(3500000);
	for (auto byte : frame) { parser.push(byte, p); }
	assert(!parser.report(p, 3500000, g) && g.timestamp == 2000300);
	assert(!parser.timedOut(5500000) && parser.timedOut(5500001));

	uint8_t mag[15] = {0xac, 0x62, 1, 0x50, 7, 0, 16, 1};

	for (unsigned i = 2; i < 13; ++i) {
		mag[13] += mag[i];
		mag[14] += mag[13];
	}

	parser.beginBatch(5000000);
	for (auto byte : mag) { assert(!parser.push(byte, p)); }
	mag[14] ^= 1;
	parser.beginBatch(6500000);
	for (auto byte : mag) { assert(!parser.push(byte, p)); }
	assert(!parser.timedOut(7000000) && parser.timedOut(7000001));
	assert(g.timestamp == 2000300);
	frame[0] = 0xb5;
	for (auto byte : frame) { assert(!parser.push(byte, p)); }
	puts("PASS partial timeout, N10-only framing, standard/KTY validity, 800 bit flips, 100 truncated prefixes, week rollover, duplicate, reversed, invalid time, sentinel");
}
