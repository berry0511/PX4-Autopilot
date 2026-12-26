#pragma once

#include "../QuadRateLoop.hpp"
#include <cassert>

#ifdef KTY_PX4_ALLOCATION
#include <ControlAllocationPseudoInverse.hpp>
#endif

// Host only. Ideal symmetric test plant, not a second allocator in flight.
// A request at k drives the plant now and becomes feedback on sample k+1.
// Use PX4's normalized pseudo-inverse and actual clipped control, not
// unconstrained demand. No uORB latency or hardware calibration is modeled.
struct PlantFeedback {
	using Loop = kty::QuadRateLoop;
#ifdef KTY_PX4_ALLOCATION
	struct Projection : ControlAllocationPseudoInverse {
		using ControlAllocationPseudoInverse::updatePseudoInverse;
	} allocator;
	bool clipped{};

	PlantFeedback()
	{
		matrix::Matrix<float, 6, 16> e{};
		for (int i = 0; i < 4; ++i) {
			e(0, i) = i == 0 || i == 3 ? -6.5f : 6.5f;
			e(1, i) = i == 0 || i == 2 ? 6.5f : -6.5f;
			e(2, i) = i < 2 ? .325f : -.325f;
			e(5, i) = -6.5f;
		}

		ControlAllocation::ActuatorVector high{};
		high.setAll(1.f);
		allocator.setActuatorMax(high);
		allocator.setActuatorMin({});
		allocator.setNormalizeRPY(true);
		allocator.setEffectivenessMatrix(e, {}, {}, 4, true);
		allocator.updatePseudoInverse();
	}
#endif

	auto apply(Loop::Sample &s, const Loop::Trace &t)
	{
#ifdef KTY_PX4_ALLOCATION
		if (t.allocation_time == s.time_us) {
			constexpr double rp = 1.4142135623730951 / 90.;
			constexpr double yaw = .5 / 90.;
			matrix::Vector<float, 6> sp{};
			sp(0) = float(t.request(0) * rp);
			sp(1) = float(-t.request(1) * rp);
			sp(2) = float(-t.request(2) * yaw);
			sp(5) = float(-t.throttle * .01);
			allocator.setControlSetpoint(sp);
			allocator.allocate();
			const auto raw = allocator.getActuatorSetpoint();
			clipped = false;
			allocator.setActuatorSetpoint(raw);
			for (unsigned i = 0; i < 4; ++i) {
				const float u = allocator.getActuatorSetpoint()(i);
				assert(u >= 0.f && u <= 1.f);
				clipped |= raw(i) < 0.f || raw(i) > 1.f;
			}

			const auto actual = allocator.getAllocatedControl();
			s.applied.previous = s.applied.sample;
			s.applied.sample = s.applied.completed = s.time_us;
			s.applied.scale = t.scale;
			s.applied.realized = {double(actual(0)) / rp, -double(actual(1)) / rp, -double(actual(2)) / yaw};
			s.applied.collective = fmax(0., -100. * double(actual(5)));
		}
		return s.applied;
#else
		(void)s;
		return t.allocation;
#endif
	}
};
