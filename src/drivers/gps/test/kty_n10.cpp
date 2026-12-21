#include "../KtyN10.hpp"
#include "../devices/src/ubx.h"
#include <cassert>
#include <cstdio>

int main()
{
	ubx_payload_rx_nav_pvt_t p{};
	p.iTOW = 604799900;
	p.fixType = 3;
	p.numSV = 10;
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
		ubx_payload_rx_nav_pvt_t out{};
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
	assert(!parser.report(p, 101, g));
	p.iTOW = 0;
	assert(parser.report(p, 102, g));
	p.iTOW = 604799900;
	assert(!parser.report(p, 103, g));
	p.iTOW = 604800000;
	assert(!parser.report(p, 104, g));
	p.iTOW = 100;
	p.hAcc = UINT32_MAX;
	assert(parser.report(p, 105, g) && !g.vel_ned_valid && g.fix_type == 0);
	puts("PASS 800 bit flips, 100 truncated prefixes, week rollover, duplicate, reversed, invalid time, sentinel");
}
