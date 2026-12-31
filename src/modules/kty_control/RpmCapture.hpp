#pragma once
#include <lib/kty/DshotTrace.h>

namespace kty
{
// H743: physical outputs 0..3 share TIM1 (timer index 0). Call only while
// excluding both the driver task and timer ISR. No asynchronous ring pointers.
struct RpmCapture {
	static uint32_t next(uint32_t s) { return s == UINT32_MAX ? 1 : s + 1; }

	static uint32_t distance(uint32_t a, uint32_t b)
	{
		return b >= a ? b - a : (UINT32_MAX - a) + b;
	}

	template<class Report>
	bool copy(const volatile struct kty_dshot_trace &t, uint32_t seq, Report &d)
	{
		const auto &r = t.rx[0][seq % KTY_DSHOT_DEPTH];

		if (!seq || !r.committed || r.sequence != seq) { return false; }

		d.epoch = r.epoch;
		d.poll_sequence = seq;
		d.tx_sequence = r.tx_sequence;
		d.rpm_sequence = r.rpm_sequence;
		d.tx_us = r.tx_us;
		d.selected_us = r.selected_us;
		d.capture_begin_us = r.capture_begin_us;
		d.capture_enabled_us = r.capture_enabled_us;
		d.decoded_us = r.decoded_us;
		d.output = r.output;
		d.result = r.result;
		d.payload = r.payload;
		d.value = r.value;
		d.bits = r.bits;
		d.packet_type = r.type;
		d.dma_status = r.dma_status;
		const auto &tx = t.tx[r.tx_sequence % KTY_DSHOT_DEPTH];

		if (!r.tx_sequence || !r.epoch || r.epoch != t.epoch || r.epoch != tx.epoch
		    || r.tx_sequence != tx.sequence || !tx.committed || r.output >= 4 || !r.tx_us
		    || tx.requested != 15 || tx.initialized != 15 || tx.bidirectional != 15
		    || tx.blocked_by || tx.timer[0].state != KTY_DSHOT_STARTED_RX
		    || tx.timer[0].start_us != r.tx_us || tx.timer[0].request_us < r.tx_us
		    || tx.timer[0].request_us > r.selected_us) { return true; }

		normal = !tx.commands;

		for (unsigned i = 0; i < 4; ++i) {
			const auto &l = tx.lane[i];

			if (!l.assigned || !l.packed || l.timer != 0 || l.motor < 0 || l.motor >= 4) { return true; }

			motors[i] = uint8_t(l.motor + 1);
			d.code[i] = l.packet >> 5;
			normal = normal && !l.scaled_3d && l.rounded && d.code[i] == l.rounded + 48;
		}

		return true;
	}

	template<class Report>
	uint16_t validate(Report &d) const
	{
		unsigned mask = 0, order = 0;

		for (unsigned i = 0; i < 4; ++i) {
			if (!motors[i]) { return 0; }

			mask |= 1u << motors[i];
			order |= unsigned(motors[i]) << (4 * i);
		}

		if (mask != 30 || d.output >= 4) { return 0; }

		d.paired = true;
		d.motor = motors[d.output];
		d.drive = normal;
		return uint16_t(order);
	}

	uint8_t motors[4]{};
	bool normal{};
};
}
