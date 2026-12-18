#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>

namespace kty
{
// N10 passive RX. The verified AC 62 / 01 07 / 92 format shares the packed
// PVT payload, not UBX framing, configuration, time sync or RTK semantics.
class N10Parser
{
public:
	template<class Packet>
	bool push(uint8_t byte, Packet &p)
	{
		static_assert(sizeof(Packet) == 92, "N10 PVT layout");
		_buf[_n++] = byte;

		// Retain a possible next frame inside a truncated or corrupt one.
		while (_n) {
			if (_buf[0] == 0xac && (_n < 2 || _buf[1] == 0x62)
			    && (_n < 3 || _buf[2] == 1) && (_n < 4 || _buf[3] == 7)
			    && (_n < 5 || _buf[4] == 92) && (_n < 6 || !_buf[5])) {
				if (_n < sizeof(_buf)) { return false; }

				uint8_t a = 0, b = 0;

				for (unsigned i = 2; i < 98; ++i) {
					a += _buf[i];
					b += a;
				}

				if (a == _buf[98] && b == _buf[99]) {
					memcpy(&p, _buf + 6, sizeof(p));
					_n = 0;
					return true;
				}
			}

			--_n;
			memmove(_buf, _buf + 1, _n);
		}

		return false;
	}

	template<class Packet, class Report>
	bool report(const Packet &p, uint64_t now, Report &g)
	{
		constexpr uint32_t week = 604800000;

		if (p.iTOW >= week) { return false; }

		if (_seen) {
			const uint32_t delta = (p.iTOW + week - _tow) % week;
			if (!delta || delta >= week / 2) { return false; }
		}

		_seen = true;
		_tow = p.iTOW;
		g = {};
		g.timestamp = now;
		g.timestamp_sample = now;
		g.satellites_used = p.numSV;
		g.heading = g.heading_offset = g.heading_accuracy = NAN;
		g.hdop = g.vdop = NAN; // pDOP is neither HDOP nor VDOP
		g.latitude_deg = p.lat * 1.e-7;
		g.longitude_deg = p.lon * 1.e-7;
		g.altitude_msl_m = p.hMSL * 1.e-3;
		g.altitude_ellipsoid_m = p.height * 1.e-3;
		g.eph = p.hAcc * .001f;
		g.epv = p.vAcc * .001f;
		g.s_variance_m_s = p.sAcc * .001f;
		g.c_variance_rad = p.headAcc * 1.745329252e-7f;
		g.vel_n_m_s = p.velN * .001f;
		g.vel_e_m_s = p.velE * .001f;
		g.vel_d_m_s = p.velD * .001f;
		g.vel_m_s = p.gSpeed * .001f;
		g.cog_rad = remainderf(p.headMot * 1.745329252e-7f, 6.283185307f);
		const bool valid = (p.flags & 1) && p.fixType == 3 && p.numSV >= 4
				   && p.lat >= -900000000 && p.lat <= 900000000
				   && p.lon >= -1800000000 && p.lon <= 1800000000
				   && p.hAcc && p.vAcc && p.hAcc != UINT32_MAX && p.vAcc != UINT32_MAX
				   && p.sAcc != UINT32_MAX && p.hMSL != INT32_MIN && p.height != INT32_MIN
				   && p.velN != INT32_MIN && p.velE != INT32_MIN && p.velD != INT32_MIN
				   && p.gSpeed >= 0 && !(p.reserved2 & 1);
		g.fix_type = valid ? 3 : 0;
		g.vel_ned_valid = valid;
		return true;
	}

private:
	uint8_t _buf[100]{};
	unsigned _n{};
	uint32_t _tow{};
	bool _seen{};
};
}
