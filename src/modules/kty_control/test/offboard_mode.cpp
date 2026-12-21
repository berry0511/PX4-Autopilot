#include "../OffboardMode.hpp"
#include <cassert>

int main()
{
	using Mode = kty::OffboardMode;
	Mode mode;
	Mode::State state{};
	Mode::Output out{};
	Mode::Event event{};
	uint64_t now = 3000000;
	auto tick = [&]() { now += 20000; assert(mode.step(now, state, event, out)); };

	for (int scenario = 0; scenario < 4; ++scenario) {
		mode.enter(now);
		state.rc.available = true;
		state.taken_off = scenario == 1;
		state.rc.throttle = scenario == 2 ? 36.f : 35.f;
		tick();
		state.rc.throttle = 24.f;
		state.rc.yaw = scenario == 3 ? 24.f : 25.f;
		const int limit = scenario == 0 ? 501 : (scenario == 3 ? 16 : 8);

		for (int i = 1; i <= limit; ++i) {
			tick();
			assert(out.request_disarm == (i == limit));
		}

		assert(!mode.step(now, state, event, out));
	}

	state = {};
	state.position_ready = true;
	mode.enter(now);
	event.command = 112;
	event.params[0] = 3.;

	for (int i = 1; i <= 150; ++i) {
		tick();
		assert(out.started == (i == 1));
		assert(out.control.lock_z && out.control.lock_xy && !out.control.lock_yaw);
		assert(out.result == (i == 150 ? Mode::Result::Finished : Mode::Result::Processing));
	}

	tick();
	assert(out.control.request_rtl && !out.started);
	mode.enter(now);
	event.command = 93;
	event.params[0] = -1.;
	event.params[1] = -1.;
	event.params[2] = 12.;
	event.params[3] = 15.;
	state.seconds_of_day = 3600 + 734;
	tick();
	assert(out.result == Mode::Result::Processing);
	state.seconds_of_day++;
	tick();
	assert(out.result == Mode::Result::Finished);
	event.params[2] = 60.;
	tick();
	assert(out.result == Mode::Result::InvalidTime);
	state.position_ready = false;
	tick();
	assert(out.result == Mode::Result::NoPosition && !out.control.lock_xy);
	state.position_ready = true;
	event.command = 112;
	tick();
	assert(out.started && out.result == Mode::Result::Processing);
	event.source_frame++;
	tick();
	assert(out.started);
	event.command = 1084;
	event.refresh = {true, true, true};
	tick();
	assert(out.dispatch_target && out.result == Mode::Result::None);
	event.command = 112;
	tick();
	state.rc.available = true;
	state.rc.pitch = 70.f;
	tick();
	assert(out.control.manual && !out.started && out.result == Mode::Result::None);
}
