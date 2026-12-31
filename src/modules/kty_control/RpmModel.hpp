#pragma once
#include <cmath>
#include <cstdint>
#include <cstring>

namespace kty
{
// TIM1 continuous response fit, separate from the isolated-step diagnostic.
// Relative grid; estimate squared electrical speed, not absolute thrust.
// Each 4 s window starts with empty difference histories. Two adjacent
// accepted windows are required. EDT is not a new measurement of speed.
class RpmModel
{
	static constexpr unsigned N = 9;
	static constexpr uint64_t window = 4000000;
	static constexpr uint64_t max_gap = 10000, max_lane_gap = 30000;
	struct Lane {
		uint32_t sequence{}, count{};
		uint64_t last{};
		float x[N]{}, old[10][N]{}, rpm[10]{}, input{}, prev{}, xx[N]{}, xy[N]{}, yy{};
		void clear()
		{
			count = 0;
			yy = 0;
			for (unsigned j = 0; j < N; j++) {
				xx[j] = xy[j] = 0;
			}
		}
	};
	Lane lanes[4]{};
	uint64_t now{}, start{}, accepted_start{}, prior_start{};
	uint32_t epoch{}, poll{}, tx{};
	uint16_t mapping{};
	float prior{}, prediction{}, base{};
	bool reject()
	{
		invalidate();
		return false;
	}
	void finish()
	{
		float lo = 2.f, hi = 0.f, sum = 0.f;
		bool accept = true;
		for (auto &z : lanes) {
			float best = -1.f, fixed = 0.f, ratio = 0.f;
			for (unsigned j = 0; j < N; j++) {
				const float score = z.xx[j] > 1.e-9f && z.yy > .05f && z.xy[j] > 0.f
							? z.xy[j] * z.xy[j] / z.xx[j] / z.yy
							: 0.f;
				if (j == 6) {
					fixed = score;
				}
				if (score > best) {
					best = score;
					ratio = grid[j];
				}
			}
			accept = accept && z.count >= 300 && best > .90f && ratio >= .5f && ratio < 1.f &&
				 1.f - best < .95f * (1.f - fixed);
			lo = fminf(lo, ratio);
			hi = fmaxf(hi, ratio);
			sum += ratio;
			z.clear();
		}
		const float estimate = sum * .25f;
		accept = accept && (hi - lo <= .20001f);
		const bool valid = accept && prior > 0.f && fabsf(prior - estimate) <= .15001f;
		prediction = valid ? base * fmaxf(.8f, 1.f + (estimate - 1.f) * (2.f / 3.f)) : 0.f;
		accepted_start = valid ? prior_start : 0;
		prior = accept ? estimate : 0.f;
		prior_start = start;
		start = now;
	}
	static constexpr float grid[N] = {.4f, .5f, .6f, .7f, .8f, .9f, 1.f, 1.2f, 1.5f};

      public:
	void configure(float seconds)
	{
		invalidate();
		base = seconds;
	}
	void invalidate()
	{
		now = start = accepted_start = prior_start = 0;
		prior = prediction = 0.f;
		epoch = poll = tx = mapping = 0;
		for (auto &l : lanes) {
			l.last = l.sequence = 0;
			l.clear();
		}
	}
	// map is the full bijection from RpmCapture::validate, not just this lane.
	template <class Packet> bool input(const Packet &p, uint16_t map)
	{
		const uint64_t r = p.decoded_us;
		if (!(base >= .004f && base <= .5f) || !map || p.output >= 4 || !p.paired || !p.drive ||
		    p.result != 4 || !p.poll_sequence || !p.tx_sequence || !p.epoch || !p.tx_us || r <= p.tx_us ||
		    r - p.tx_us > 1000 || p.motor < 1 || p.motor > 4 ||
		    unsigned(p.motor) != ((unsigned(map) >> (4 * p.output)) & 15u) || p.payload > 4095 ||
		    p.dma_status != 0x30 || (p.bits != 19 && p.bits != 20)) {
			return reject();
		}
		if (now && (map != mapping || p.epoch != epoch || p.poll_sequence != poll + 1 ||
			    p.tx_sequence != tx + 1 || r <= now || r - now > max_gap)) {
			return reject();
		}
		for (unsigned i = 0; i < 4; i++) {
			if (p.code[i] <= 48 || p.code[i] >= 2047 ||
			    (lanes[i].last && r - lanes[i].last > max_lane_gap)) {
				return reject();
			}
		}
		auto &l = lanes[p.output];
		if (!p.packet_type) {
			const int mant = p.payload & 511, period = mant << (p.payload >> 9);
			if (!p.rpm_sequence || !(mant & 256) || period == 65408 ||
			    p.value != (600000 + period / 2) / period ||
			    (l.sequence && p.rpm_sequence != l.sequence + 1)) {
				return reject();
			}
		} else if (p.rpm_sequence || p.packet_type > 14 || p.packet_type % 2 ||
			   p.packet_type != (p.payload >> 8) || int(p.payload & 255) != p.value) {
			return reject();
		}
		if (!now) {
			start = r;
		}
		float alpha[N]{};
		if (now) {
			const float dt = float(r - now) * 1.e-6f / base;
			for (unsigned j = 0; j < N; j++) {
				alpha[j] = -expm1f(-dt / grid[j]);
			}
		}
		for (unsigned i = 0; i < 4; i++) {
			auto &z = lanes[i];
			const float v = float(p.code[i] - 48) * .0005f;
			// One poll transport delay and causal zero-order hold.
			for (unsigned j = 0; j < N; j++) {
				z.x[j] = now ? z.x[j] + alpha[j] * (z.prev - z.x[j]) : v * v;
			}
			z.prev = now ? z.input : v * v;
			z.input = v * v;
		}
		epoch = p.epoch;
		now = r;
		poll = p.poll_sequence;
		tx = p.tx_sequence;
		mapping = map;
		if (!p.packet_type) {
			l.last = now;
			l.sequence = p.rpm_sequence;
			const float y = float(p.value) * float(p.value) / 250000.f;
			const unsigned slot = l.count % 10;
			if (l.count >= 10) {
				const float dy = y - l.rpm[slot];
				l.yy += dy * dy;
				for (unsigned j = 0; j < N; j++) {
					const float dx = l.x[j] - l.old[slot][j];
					l.xx[j] += dx * dx;
					l.xy[j] += dx * dy;
				}
			}
			l.rpm[slot] = y;
			for (unsigned j = 0; j < N; j++) {
				l.old[slot][j] = l.x[j];
			}
			l.count++;
		}
		if (now - start >= window) {
			finish();
		}
		return true;
	}
	template <class Model> void snapshot(Model &m, uint64_t stamp) const
	{
		m.timestamp = stamp;
		m.configured_tau = base;
		m.epoch = epoch;
		m.decoded_us = now;
		m.evidence_start_us = accepted_start;
		m.oldest_rpm_us = now;
		for (auto &l : lanes) {
			if (l.last < m.oldest_rpm_us) {
				m.oldest_rpm_us = l.last;
			}
		}
		m.prediction_tau = prediction;
		if (!(read(m, stamp, 1, base) > 0.f)) {
			m.prediction_tau = 0.f;
		}
	}
	// Read anew on every observer tick. A stopped producer cannot renew a sample.
	template <class Model> static float read(const Model &m, uint64_t stamp, uint64_t armed, float configured)
	{
		return armed && m.epoch && !std::memcmp(&m.configured_tau, &configured, sizeof(configured)) &&
			       m.prediction_tau >= .8f * configured && m.prediction_tau < configured &&
			       m.evidence_start_us >= armed && m.evidence_start_us <= m.oldest_rpm_us &&
			       m.oldest_rpm_us <= m.decoded_us && m.decoded_us - m.evidence_start_us >= 2 * window &&
			       m.decoded_us <= m.timestamp && m.timestamp <= stamp && stamp - m.decoded_us <= max_gap &&
			       stamp - m.oldest_rpm_us <= max_lane_gap
			   ? m.prediction_tau
			   : 0.f;
	}
};
} // namespace kty
