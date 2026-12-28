#pragma once

#include <uORB/topics/debug_array.h>
#include <cstring>
#include <cmath>
#include "PilotModes.hpp"

namespace kty
{
// Output-only tap. No subscription, clock advance or decision returned to flight code.
// Keep debug_array 743 and its first-failure latch independent. See README for layout.
class FlightDiagnostics
{
public:
	void endWindow()
	{
		_until = 0;
		_count = 0;
		_down = false;
		_ready = false;
	}

	void accepted(uint64_t arm, uint64_t checked, uint64_t sample, uint64_t stick, float throttle,
		      unsigned nav, HeightControl::Command command, const QuadRateLoop::Trace &trace,
		      float position, float velocity, float acceleration, float imu, float sent, bool idle)
	{
		if (arm != _arm) {
			endWindow();
			_arm = arm;
		}

		const bool down = throttle < -float(PilotModes::neutral);
		if (down) { _until = checked + 2500000; }

		if (!_until || checked > _until) {
			endWindow();
			return;
		}

		auto *d = _packet.data;

		if (!_count) {
			d[24] = d[25] = throttle;
			d[26] = sent;
			d[27] = 0.f;
			d[28] = 0.f;
			d[29] = 0.f;
			stamp(49, 0);
			_released = false;
		}

		if (throttle < d[24]) { d[24] = throttle; }
		if (throttle > d[25]) { d[25] = throttle; }
		if (sent > d[26]) { d[26] = sent; }

		if (_down && fabsf(throttle) <= float(PilotModes::neutral) && !_released) {
			stamp(27, sample);
			stamp(49, stick);
			_released = true;
		}

		_down = down;
		++_count;
		if (command == HeightControl::Command::Lock) { d[29] += 1.f; }

		if (checked < _next) { return; }

		const auto &z = trace.height;
		const auto &reply = trace.allocation;
		stamp(2, sample);
		stamp(4, stick);
		d[6] = throttle;
		d[7] = float(nav);
		d[8] = float(command);
		d[9] = float(z.mode);
		d[10] = position;
		d[11] = velocity;
		d[12] = acceleration;
		d[13] = imu;
		d[14] = float(z.trajectory.first);
		d[15] = float(z.velocity);
		d[16] = float(z.acceleration);
		d[17] = float(z.error);
		d[18] = float(z.boost);
		d[19] = float(trace.vertical.hover);
		d[20] = float(trace.vertical.acceleration);
		d[21] = float(z.throttle);
		d[22] = sent;
		d[23] = !reply.missing && reply.sample && reply.completed ? float(reply.collective) : NAN;
		stamp(43, reply.sample);
		stamp(45, reply.completed);
		stamp(47, arm);
		d[51] = float(checked - sample);
		d[52] = idle ? 1.f : 0.f;
		d[53] = float(z.trajectory.value);
		stamp(54, trace.allocation_time);
		d[56] = float(trace.vertical.gain);
		_ready = true;
	}

	void rejected(uint64_t arm, uint64_t checked, uint64_t gyro, uint64_t accel, uint64_t read_delay,
		      uint64_t entered, unsigned reason, bool fresh, unsigned total)
	{
		// Latest event has its own arm and endpoints. Counter gaps reveal coalescing.
		auto *d = _packet.data;
		d[30] = float(total);
		d[31] = float(reason);
		stamp(32, checked);
		stamp(34, gyro);
		stamp(36, accel);
		d[38] = float(read_delay);
		d[39] = float(checked - entered);
		d[40] = fresh ? 1.f : 0.f;
		stamp(41, arm);
		_repeats = 3;
	}

	template<class Publisher>
	void flush(uint64_t now, uint64_t heartbeat, Publisher &publisher)
	{
		const bool ready = _ready;
		_ready = false;

		if ((!ready && !_repeats) || now < _next || now < heartbeat || now - heartbeat < 24000
		    || now - heartbeat >= 992000) { return; }

		_next = now + 20000;
		_packet.id = 744;
		memcpy(_packet.name, "KTY_ZT1", 8);
		_packet.timestamp = now;
		_packet.data[0] = float(++_sequence);
		_packet.data[1] = ready ? float(_count) : 0.f;
		_packet.data[57] = float(_repeats);

		if (publisher.publish(_packet)) {
			if (ready) { _count = 0; }
			if (_repeats) { --_repeats; }
		}
	}

private:
	void stamp(unsigned index, uint64_t us)
	{
		_packet.data[index] = float(us / 1000000);
		_packet.data[index + 1] = float(us % 1000000);
	}

	debug_array_s _packet{};
	uint64_t _next{}, _arm{}, _until{};
	unsigned _count{}, _sequence{}, _repeats{};
	bool _down{}, _ready{}, _released{};
};
}
