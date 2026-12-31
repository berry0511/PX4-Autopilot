#include "../RpmCapture.hpp"
#include "../RpmShadow.hpp"
#include <uORB/topics/kty_rpm_trace.h>
#include <cassert>
#include <cstdio>

using Capture = kty::RpmCapture;
using Report = kty_rpm_trace_s;

static void capture()
{
	assert(Capture::next(UINT32_MAX) == 1 && Capture::distance(UINT32_MAX - 1, 2) == 3);
	struct kty_dshot_trace t{};
	auto &r = t.rx[0][1];
	r.sequence = 9;
	r.tx_sequence = 10;
	r.output = 2;
	r.tx_us = 111;
	r.selected_us = 141;
	r.epoch = t.epoch = 1;
	auto &tx = t.tx[2];
	tx.sequence = 10;
	tx.committed = tx.epoch = 1;
	tx.requested = tx.initialized = tx.bidirectional = 15;
	tx.timer[0] = {111, 112, KTY_DSHOT_STARTED_RX};

	for (int i = 0; i < 4; ++i) {
		auto &l = tx.lane[i];
		l.motor = int8_t(3 - i);
		l.assigned = l.packed = 1;
		l.rounded = 400;
		l.packet = 448 << 5;
	}

	Report d{};
	Capture c{};
	assert(!c.copy(t, 9, d));
	r.committed = 1;
	assert(!c.copy(t, 1, d));
	assert(c.copy(t, 9, d) && c.validate(d) == 0x1234 && d.paired && d.drive && d.motor == 2);
	tx.lane[0].scaled_3d = 1;
	d = {};
	c = {};
	assert(c.copy(t, 9, d) && c.validate(d) && d.paired && !d.drive);
	tx.lane[0].motor = tx.lane[1].motor;
	d = {};
	c = {};
	assert(c.copy(t, 9, d) && !c.validate(d) && !d.paired);
	tx.epoch++;
	c = {};
	assert(c.copy(t, 9, d) && !c.validate(d));
}

static unsigned run(int fault)
{
	kty::RpmShadow shadow{};
	unsigned count = 0, seq[4]{};

	for (unsigned i = 0; i < 640; ++i) {
		Report d{};
		d.poll_sequence = d.tx_sequence = i + 1;
		d.epoch = 1;
		d.drive = d.paired = true;
		d.tx_us = 1000000 + 2500 * i;
		d.capture_begin_us = d.selected_us = d.tx_us + 40;
		d.capture_enabled_us = d.tx_us + 45;
		d.decoded_us = d.tx_us + 250;
		d.output = i % 4;
		d.result = KTY_BDSHOT_DECODED;
		d.bits = 21;
		const bool high = i >= 200 && i < 420;
		for (auto &code : d.code) { code = high ? 1148 : 748; }

		const float t = float(i) * 2.5f;
		const float y = i < 200 ? 320.f : high ? 600.f - 280.f * expf(-fmaxf(0.f, t - 506.f) / 40.f)
				: 320.f + 280.f * expf(-fmaxf(0.f, t - 1056.f) / 60.f);
		unsigned period = unsigned(600000.f / y + .5f), shift = 0;

		while (period > 511) { period >>= 1; ++shift; }

		d.payload = uint16_t((shift << 9) | period);
		period <<= shift;
		d.value = (600000 + period / 2) / period;
		d.rpm_sequence = ++seq[d.output];

		if ((i >= 240 && i <= 243) || (i >= 460 && i <= 463)) {
			if (fault == 1) { d.result = KTY_BDSHOT_BAD_CRC; }
			if (fault == 2) { d.rpm_sequence--; }
			if (fault == 3) { d.paired = false; }
			if (fault == 4) { d.capture_enabled_us = 0; }
			if (fault == 5) { d.value++; }
			if (fault == 6) { d.bits = 17; }
			if (fault == 7) { d.epoch++; }
			if (fault == 8) { d.poll_sequence++; }
			if (fault == 9) { d.tx_sequence++; }
			if (fault == 10) { d.drive = false; }
			if (fault == 11) { d.payload = 4095; }
			if (fault == 12) { d.rpm_sequence = 0; }
		}

		if (i == 304 && !fault) {
			d.packet_type = 2;
			d.payload = 0x220;
			d.value = 32;
			d.rpm_sequence = 0;
			--seq[d.output];
		}

		shadow.update(d, 0x1234);

		if (std::isfinite(d.apparent_tau_ms)) {
			assert(d.rising == high);
			assert(fabsf(d.apparent_tau_ms - (high ? 40.f : 60.f)) < 3.f);
			assert(fabsf(d.apparent_delay_ms - 6.f) < 3.f);
			++count;
		}
	}

	return count;
}

int main()
{
	capture();
	assert(run(0) == 8);
	for (int i = 1; i <= 12; ++i) { assert(run(i) == 0); }
	puts("PASS TIM1 wrap, re-use, epoch, slot, 3D, duplicated motor, 8 steps, EDT and 12 invalid streams");
}
