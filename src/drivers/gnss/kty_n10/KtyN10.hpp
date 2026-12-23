#pragma once
#include <stdint.h>
#include <string.h>
#include <math.h>

namespace kty
{
// N10 AC 62, class 01/07. Little-endian wire offsets, not a GPSDrivers type.
struct N10Pvt {
	uint32_t iTOW;
	uint8_t time_fields[16];
	uint8_t fixType, flags, reserved1, numSV;
	int32_t lon, lat, height, hMSL;
	uint32_t hAcc, vAcc;
	int32_t velN, velE, velD, gSpeed, headMot;
	uint32_t sAcc, headAcc;
	uint16_t pDOP, reserved2;
	uint8_t tail[12];
};

static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "N10 needs little-endian decoding");
static_assert(sizeof(N10Pvt) == 92, "N10 PVT layout");

// AC62 01/50: the module has no magnetic sensor timestamp or counter.
// MAX wire polarity and scale. Mount rotation belongs to PX4 CAL_MAG.
struct N10Field {
	int16_t xyz[3]{};
	bool valid{}, delayed{};
	float gauss(unsigned i) const { return -.003f * float(xyz[i]); }

	bool changed(const N10Field &old) const { return memcmp(xyz, old.xyz, sizeof(xyz)) != 0; }
};

struct N10Freshness {
	N10Field last{};
	uint64_t changed{}, emitted{};

	bool accept(const N10Field &sample, uint64_t now)
	{
		if (!sample.valid || sample.delayed || now <= emitted) { return false; }

		if (!last.valid || sample.changed(last)) {
			changed = now;
			last = sample;
		}

		// One per read batch. An exactly frozen vector must not renew yaw indefinitely.
		if (now - changed > 1000000) { return false; }

		emitted = now;
		return true;
	}
};

class N10Parser
{
public:
	// Start the deadline on first bytes, including a partial first frame.
	// Noise and rejected timestamps must not extend the session.
	void beginBatch(uint64_t now) { if (!_since) { _since = now; } }
	bool timedOut(uint64_t now) const { return _since && now - _since >= 500000; }

	bool push(uint8_t byte, N10Pvt &p, N10Field *mag = nullptr)
	{
		if (mag) { mag->valid = false; }

		_buf[_n++] = byte;

		// Retain a possible next frame inside a truncated or corrupt one.
		while (_n) {
			const bool field = _n >= 4 && _buf[3] == 0x50;
			const unsigned payload = field ? 7 : 92;
			const unsigned size = payload + 8;

			if (_buf[0] == 0xac && (_n < 2 || _buf[1] == 0x62)
			    && (_n < 3 || _buf[2] == 1) && (_n < 4 || _buf[3] == 7 || field)
			    && (_n < 5 || _buf[4] == payload) && (_n < 6 || !_buf[5])) {
				if (_n < size) { return false; }

				uint8_t a = 0, b = 0;

				for (unsigned i = 2; i < size - 2; ++i) {
					a += _buf[i];
					b += a;
				}

				if (a == _buf[size - 2] && b == _buf[size - 1]) {
					if (!field) {
						memcpy(&p, _buf + 6, sizeof(p));
						_n = 0;
						return true;
					}

					// A frame uncovered inside a broken longer packet has unknown age.
					if (mag && _buf[6] == 0x10) {
						mag->delayed = _n != size;
						memcpy(mag->xyz, _buf + 7, sizeof(mag->xyz));
						mag->valid = mag->xyz[0] || mag->xyz[1] || mag->xyz[2];
					}

					_n -= size;
					memmove(_buf, _buf + size, _n);
					continue;
				}
			}

			--_n;
			memmove(_buf, _buf + 1, _n);
		}

		return false;
	}

	template<class Report>
	bool report(const N10Pvt &p, uint64_t now, Report &g)
	{
		constexpr uint32_t week = 604800000;

		if (p.iTOW >= week) { return false; }

		if (_seen) {
			const uint32_t delta = (p.iTOW + week - _tow) % week;
			if (!delta || delta >= week / 2) { return false; }
		}

		_since = now;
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

	// Preserve the integer observations, but do not let a rejected fix
	// qualify on the KTY path. The byte dump retains the original flags.
	template<class Raw>
	static void observation(const N10Pvt &p, bool valid, Raw &raw)
	{
		raw.itow_ms = p.iTOW;
		raw.latitude_e7 = p.lat;
		raw.longitude_e7 = p.lon;
		raw.altitude_msl_mm = p.hMSL;
		raw.velocity_ned_mm_s[0] = p.velN;
		raw.velocity_ned_mm_s[1] = p.velE;
		raw.velocity_ned_mm_s[2] = p.velD;
		raw.h_acc_mm = p.hAcc;
		raw.v_acc_mm = p.vAcc;
		raw.s_acc_mm_s = p.sAcc;
		raw.pdop_raw = valid && p.pDOP ? p.pDOP : UINT16_MAX;
		raw.fix_type = valid ? p.fixType : 0;
		raw.flags = valid ? p.flags : 0;
		raw.num_sv = p.numSV;
		raw.has_pvt = true;
	}

private:
	uint8_t _buf[100]{};
	unsigned _n{};
	uint32_t _tow{};
	uint64_t _since{};
	bool _seen{};
};
}
