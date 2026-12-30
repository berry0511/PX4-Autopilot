#pragma once

#include <lib/kty/DshotTrace.h>
#include <cmath>
#include <cstdint>

namespace kty
{
// Passive TIM1 quad diagnostics. Only the producer's proven eRPM observations
// enter this separate step response estimate. Never feed it to an observer.
class RpmShadow
{
	struct Lane {
		uint64_t start{}, last{};
		uint32_t rpm{};
		uint16_t code{};
		int32_t base{}, tail[4]{};
		unsigned samples{}, count{};
		struct Point { float ms, value; } points[48]{};

		bool settled(int32_t &mean) const
		{
			if (samples < 4) { return false; }

			int32_t sum = 0;

			for (auto x : tail) { sum += x; }

			mean = sum / 4;

			for (auto x : tail) {
				if (fabsf(float(x - mean)) > .02f * float(mean)) { return false; }
			}

			return true;
		}

		// Estimate response between 20% and 80%. Only report a single
		// event after the final plateau; no cached estimate on a later poll.
		template<class Report>
		void finish(Report &d)
		{
			int32_t end{};

			if (!settled(end) || count < 5 || fabsf(float(end - base)) < .2f * float(base)
			    || (end > base) != d.rising) { return; }

			float prior = 0.f, prior_ms = 0.f, t20 = -1.f, t80 = -1.f;

			for (unsigned i = 0; i < count; ++i) {
				const float z = (points[i].value - float(base)) / float(end - base);
				const float ms = points[i].ms;
				if (z < -.08f || z > 1.1f || z < prior - .08f || (i == 0 && z >= .2f)) { return; }

				if (prior < .2f && z >= .2f && t20 < 0.f) {
					t20 = prior_ms + (ms - prior_ms) * (.2f - prior) / (z - prior);
				}

				if (prior < .8f && z >= .8f && t80 < 0.f) {
					t80 = prior_ms + (ms - prior_ms) * (.8f - prior) / (z - prior);
				}

				prior = z;
				prior_ms = ms;
			}

			if (t20 < 0.f || t80 <= t20) { return; }

			const float tau = (t80 - t20) / 1.38629436f;
			const float delay = t20 - .22314355f * tau;
			if (tau < 8.f || tau > 130.f || delay < 0.f || delay > 20.f) { return; }

			d.apparent_tau_ms = tau;
			d.apparent_delay_ms = delay;
		}

		bool up{};

		void command(uint16_t next, uint64_t time)
		{
			if (next == code) { return; }

			const bool step = start && time > start && time - start >= 400000
					  && fabsf(float(int(next) - int(code))) >= 240.f && settled(base);
			if (!step) { base = 0; }

			up = next > code;
			start = time;
			code = next;
			samples = count = 0;
		}

		template<class Report>
		void observe(Report &d)
		{
			if (!last || d.rpm_sequence != rpm + 1 || d.decoded_us <= last || d.decoded_us - last > 25000) {
				base = 0;
				samples = count = 0;
				start = d.tx_us;
			}

			rpm = d.rpm_sequence;
			last = d.decoded_us;
			tail[samples++ % 4] = d.value;
			if (base) {
				const uint64_t elapsed = last - start;
				if (count < 48) { points[count++] = {float(elapsed) * .001f, float(d.value)}; }

				if (elapsed >= 400000) {
					d.rising = up;
					finish(d);
					base = 0;
				}
			}
		}
	};

public:
	template<class Report>
	void update(Report &d, uint16_t mapping)
	{
		d.apparent_tau_ms = d.apparent_delay_ms = NAN;
		d.rising = false;

		if (!d.drive || !d.paired || d.epoch != _epoch || !d.epoch || d.tx_sequence != _tx + 1
		    || d.poll_sequence != _poll + 1 || d.tx_us <= _time || d.tx_us - _time > 25000 || mapping != _map) {
			for (auto &lane : _lanes) { lane = {}; }
		}

		_tx = d.tx_sequence;
		_epoch = d.epoch;
		_poll = d.poll_sequence;
		_map = mapping;
		_time = d.tx_us;

		if (!d.drive || !d.paired || !d.epoch || d.output >= 4) { return; }

		for (unsigned i = 0; i < 4; ++i) { _lanes[i].command(d.code[i], d.tx_us); }

		auto &lane = _lanes[d.output];

		// Interleaved EDT is not a speed update. Never renew the RPM age.
		if (d.result == KTY_BDSHOT_DECODED && d.packet_type && !d.rpm_sequence
		    && d.payload < 4096 && (d.payload >> 8) == d.packet_type && !(d.payload & 256)) { return; }

		if (d.result != KTY_BDSHOT_DECODED || !d.rpm_sequence || d.packet_type != 0
		    || d.bits < 18 || d.bits > 24 || d.payload > 4095 || !(d.payload & 256) || d.payload == 4095
		    || d.value <= 0 || d.tx_us > d.selected_us || d.selected_us > d.capture_begin_us
		    || d.capture_begin_us > d.capture_enabled_us || d.capture_enabled_us > d.decoded_us
		    || d.decoded_us - d.tx_us > 20000) {
			lane = {};
			return;
		}

		const unsigned period = (d.payload & 511u) << (d.payload >> 9);

		if (unsigned(d.value) != (600000u + period / 2) / period) {
			lane = {};
			return;
		}

		lane.observe(d);
	}

private:
	Lane _lanes[4]{};
	uint32_t _tx{}, _epoch{}, _poll{};
	uint64_t _time{};
	uint16_t _map{};
};
}
