#include "X500Shadow.hpp"
#include "../PilotModes.hpp"
#include "PlantFeedback.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

int main()
{
	constexpr uint64_t t = 1000000;

	for (int axis = 0; axis < 3; ++axis) {
		matrix::Vector3d request{};
		request(axis) = axis == 2 ? -1. : 1.;
		kty::QuadAllocation q{};
		assert(kty::QuadAllocation::solve(50., 40., request, q, kty::QuadAllocation::Spin::X500));
		actuator_motors_s frame{};
		assert(kty::x500Shadow(q, t, t + 2500, frame));
		const auto &u = frame.control;
		// Positive roll: left up. Positive stick pitch: rear up. Positive
		// clockwise yaw: increase CCW pair. Logical FR,RL,FL,RR.
		if (axis == 0) { assert(u[1] > u[0] && u[2] > u[3]); }
		if (axis == 1) { assert(u[1] > u[2] && u[3] > u[0]); }
		if (axis == 2) { assert(u[0] > u[2] && u[1] > u[3]); }
		for (unsigned i = 4; i < frame.NUM_CONTROLS; ++i) { assert(std::isnan(u[i])); }

		assert(!kty::x500Shadow(q, t, t + 2501, frame));
		q.rotor[3] = NAN;
		assert(!kty::x500Shadow(q, t, t, frame));
	}
	kty::PilotModes modes;
	PlantFeedback plant;
	kty::QuadRateLoop::Sample in{};
	in.idle = true;
	in.cosine = cos(.35);
	in.tilt = matrix::Quatd{matrix::Euler<double>{.35, 0., 0.}};

	for (unsigned i = 0; i < kty::Timing::observer_hz; ++i) {
		in.time_us = t + kty::Timing::period_us * i;
		kty::QuadRateLoop::Trace trace{};
		assert(modes.step(kty::PilotModes::Mode::Stabilized, {1., -1., 1., -.81}, {}, in, 0., trace));

		if (i) {
			assert(trace.allocation_time == in.time_us - ((i + 1) % kty::Timing::control_divisor) * kty::Timing::period_us);
#ifdef KTY_PX4_ALLOCATION
			assert(trace.throttle == 0. && trace.request.norm() == 0.);
#else
			for (auto r : trace.allocation.rotor) { assert(r == 10.); }
#endif

			assert(trace.allocation.realized.norm() == 0. && trace.allocation.collective == 0.);
		}
	}
	modes.clear();
	in = {};
	in.cosine = 1.;
	for (unsigned i = 0; i < 600; ++i) {
		in.time_us = t + kty::Timing::period_us * i;
		in.up_acceleration = i < 500 ? 220. : 0.;
		in.idle = i >= 500;
		kty::QuadRateLoop::Trace trace{};
		assert(modes.step(kty::PilotModes::Mode::Stabilized, {0., 0., 0., in.idle ? -1. : 0.}, {}, in, 0., trace));
		plant.apply(in, trace);
		if (in.idle) { assert(trace.flight.airborne && trace.flight.pre_rp && trace.flight.pre_yaw); }
	}

	puts("PASS low stick preserves airborne feedback for 100 simulated ticks");
	puts("PASS allocations: full stick plus 0.35 rad tilt at idle");
	puts("PASS Quad X signs and freshness");
}
