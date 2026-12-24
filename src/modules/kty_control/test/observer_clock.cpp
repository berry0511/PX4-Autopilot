#include "../ObserverClock.hpp"
#include "../NativeAllocation.hpp"
#include <uORB/topics/kty_control_history.h>
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <initializer_list>

using C = kty::ObserverClock;
using T = kty::Timing;

static kty_control_history_s pairAt(uint64_t g, uint64_t a, unsigned dg, unsigned da)
{
	kty_control_history_s p{};
	p.epoch = 123;
	p.timestamp = p.imu.timestamp = std::max(g, a);
	p.imu.timestamp_sample = g;
	p.accel_end = a;
	p.imu.delta_angle_dt = dg;
	p.imu.delta_velocity_dt = da;
	return p;
}

static void edges()
{
	C c;
	constexpr uint64_t b = 1000000;
	{
		C stalled;
		assert(stalled.accept(pairAt(b, b, C::period, C::period), b));
		auto p = pairAt(b + 2 * C::period, b + 2 * C::period, C::period, C::period);
		assert(!stalled.accept(p, p.timestamp) && stalled.singleHole(p));
		++p.epoch;
		assert(!stalled.singleHole(p));
		--p.epoch;
		++p.accel_end;
		assert(!stalled.singleHole(p));
		auto async = pairAt(b + 3 * 1498, b + 3 * 1234, 1498, 1234);
		assert(!stalled.singleHole(async));
		async.clip_gyro_start = b;
		async.clip_accel_start = b;
		assert(stalled.singleHole(async));
		--async.clip_accel_start;
		assert(!stalled.singleHole(async));
		assert(!stalled.progressExpired(b + C::progress_limit - 1, b));
		assert(stalled.progressExpired(b + C::progress_limit, b));
	}
	assert(!c.valid(b) && c.due(b) && !c.due(b) && !c.due(b + C::period - 1));
	assert(c.due(b + C::period) && !c.missed());
	assert(c.due(b + 4 * C::period + 10) && c.missed() && c.tick() == b + 4 * C::period);
	assert(!c.due(b + 4 * C::period + 100) && c.next() == b + 5 * C::period);
	auto p = pairAt(b + 200, b, 1498, 1234);
	assert(!c.accept(p, b) && c.accept(p, b + 200));
	assert(!c.accept(p, b + 200)); // duplicate packet, not a cache read
	assert(c.evidence() == b && c.valid(b + C::max_age) && !c.valid(b + C::max_age + 1));
	assert(c.eligible(b + C::max_age - C::commit_budget, 0));
	assert(!c.eligible(b + C::max_age - C::commit_budget + 1, 0));
	assert(!c.eligible(b + 200, b));
	p = pairAt(b + 1698, b + 2468, 1498, 2468);
	p.epoch++;
	assert(!c.accept(p, p.timestamp));
	p.epoch--;
	p.imu.delta_velocity_dt--;
	assert(!c.accept(p, p.timestamp));
	p.imu.delta_velocity_dt++;
	p.imu.delta_angle_clipping = 1;
	assert(!c.accept(p, p.timestamp));
	p.imu.delta_angle_clipping = 0;
	assert(c.accept(p, p.timestamp) && c.evidence() == b + 1698);
	assert(c.progressExpired(b + C::progress_limit, b) && !c.progressExpired(b + C::progress_limit - 1, b));
	c.invalidate();
	assert(!c.valid(p.timestamp));
	kty::NativeAllocation::FeedbackWindow w;
	w.sent.push({b, 1., {1., 1., 1.}, b + 833, b + 1111});
	assert(!w.accept(b + 833, b + 1500) && w.accept(b, b + 1500));
	assert(w.tick == b + 833 && w.published == b + 1111 && !w.accept(b, b + 2000));
	puts("PASS deadlines, no bursts, reset, endpoint continuity, clipping, duplicate, age, feedback ID/phase");
}

// Nominal, unjittered control deadlines. Synthetic endpoint pairing, not a flight replay.
// Measure potential sends; production control computation and final gate are separate.
static void sweep(unsigned delay, unsigned compute)
{
	constexpr uint64_t origin = 1000000;
	unsigned sent = 0, expired = 0, held = 0, stale = 0, fresh_stale = 0, intervals = 0;
	uint64_t max_gap = 0;
	for (unsigned phase = 0; phase < C::period; phase += 50) {
		C c;
		uint64_t last_a = origin, last_send = 0, attempted = 0;
		unsigned div = 0, n = 1;
		for (uint64_t t = origin + phase; t < origin + phase + 3000000; t += C::period) {
			assert(c.due(t));
			bool updated = false;
			while (true) {
				const uint64_t dg = T::observer_hz == 800 ? 1498 : 4000;
				const uint64_t g = origin + n * dg;
				const uint64_t a = T::observer_hz == 800 ? origin + ((g - origin + 617) / 1234) * 1234 : g;
				const auto p = pairAt(g, a, dg, a - last_a);
				if (p.timestamp + delay > t) { break; }
				assert(c.accept(p, t));
				last_a = a;
				updated = true;
				++n;
			}
			if (!c.evidence()) { continue; }
			++intervals;
			if (!c.valid(t)) { ++stale; fresh_stale += updated; div = 0; continue; }
			if (!updated) { ++held; }
			if (div + 1 < T::control_divisor) { ++div; continue; }
			if (!c.eligible(t, attempted)) { continue; }
			assert(c.evidence() > attempted);
			attempted = c.evidence();
			div = 0;
			if (!c.valid(t + compute)) { ++expired; continue; }
			if (last_send) {
				assert(t - last_send >= C::period * T::control_divisor);
				max_gap = std::max(max_gap, t - last_send);
			}
			last_send = t;
			++sent;
		}
	}
	printf("Hz=%u delay=%u cost=%u periods=%u held=%u stale=%u newly_stale=%u late=%u eligible/s=%.1f max_gap_us=%llu\n",
	       T::observer_hz, delay, compute, intervals, held, stale, fresh_stale, expired,
	       double(sent) * T::observer_hz / intervals, (unsigned long long)max_gap);
	if (compute <= C::commit_budget) { assert(!expired); }
}

int main()
{
	edges();
	for (unsigned d : {300, 800, 950}) {
		for (unsigned cost : {250, 500, 993}) { sweep(d, cost); }
	}
}
