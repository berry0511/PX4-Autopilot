#include "../FlightDiagnostics.hpp"
#include <cassert>
#include <cstring>

int main()
{
	using D = kty::FlightDiagnostics;
	using C = kty::HeightControl::Command;
	struct Sink {
		debug_array_s last{};
		unsigned count{};
		bool publish(const debug_array_s &d)
		{
			if (count) { assert(d.timestamp >= last.timestamp + 20000); }
			assert(d.id == 744 && d.data[0] == count + 1);
			last = d;
			++count;
			return true;
		}
	} sink;
	D tap{};
	kty::QuadRateLoop::Trace trace{};
	trace.height.velocity = 54.;
	trace.height.acceleration = -29.;
	trace.height.boost = 99.;
	trace.vertical.acceleration = -42.;
	trace.height.diagnostic_jerk = 266.;
	uint64_t arm = 1000000;
	const auto step = [&](uint64_t t, float stick) {
		const auto command = fabsf(stick) > kty::PilotModes::neutral ? C::Velocity : C::Lock;
		trace.allocation_time = t - 100;
		trace.height.mode = command;
		tap.accepted(arm, t, t - 200, t - 300, stick, 2, command, trace, 3.f, .5f, .1f, -.4f, 33.f, false,
			     {t - 100, t - 90, t - 80, t - 60, 42, true});
		tap.flush(t, t / 1000000 * 1000000, sink);
	};
	constexpr float dead = kty::PilotModes::neutral;
	step(1100000, dead);
	step(1120000, -dead);
	assert(!sink.count);
	step(1140000, .8f);
	const auto &d = sink.last.data;
	assert(sink.count == 1 && !strcmp(sink.last.name, "KTY_ZT2"));
	assert(d[1] == 1 && d[6] == .8f && d[9] == 2 && d[57] == 0);
	assert(d[13] == -.4f && d[15] == 54 && d[16] == -29 && d[18] == 99 && d[20] == -42 && d[32] == 266);
	step(1150000, 0);
	assert(sink.count == 1);
	step(1160000, 0);
	assert(sink.count == 2 && d[1] == 2 && d[9] == 3 && d[27] == 0 && d[49] == 0);
	step(3640000, 0);
	assert(sink.count == 3);
	step(3660000, 0);
	assert(sink.count == 3);

	// A climb refreshes the window but cannot synthesize a descent release.
	step(3700000, -.5f);
	step(3720000, 0);
	assert(d[27] == 3 && d[28] == 719800 && d[49] == 3 && d[50] == 719700);
	step(3820000, .5f);
	step(6300000, 0);
	assert(sink.count == 7 && d[27] == 0 && d[49] == 0);
	arm = 6301000;
	step(6320000, 0);
	assert(sink.count == 7);
	step(6340000, .6f);
	tap.endWindow();
	step(6360000, 0);
	assert(sink.count == 8);

	// Keep the heartbeat slot clear and rejection metadata intact.
	step(6993000, .4f);
	step(7010000, .4f);
	assert(sink.count == 8);
	tap.rejected(arm, 7023000, 7022500, 7022400, 3, 7022200, 3, true, 17);
	step(7024000, 0);
	assert(sink.count == 9 && !strcmp(sink.last.name, "KTY_ZT1"));
	assert(d[1] == 3 && d[30] == 17 && d[31] == 3 && d[57] == 3);
}
