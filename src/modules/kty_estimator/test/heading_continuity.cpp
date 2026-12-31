#include "../NavigationOutput.hpp"
#include "../../kty_control/PilotModes.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

int main()
{
	using Output = kty::NavigationOutput;
	using T = kty::Timing;
	using Modes = kty::PilotModes;
	using Guidance = Modes::Guidance;
	using Mode = Modes::Mode;
	const uint64_t stamp = 2000000;
	assert(!Output::currentAid(stamp, stamp, 0, 50.f));
	assert(!Output::currentAid(stamp, stamp, stamp + 1, 50.f));
	assert(!Output::currentAid(stamp, stamp - 1, stamp, 50.f));
	assert(!Output::currentAid(stamp, stamp, stamp, NAN));
	assert(!Output::currentAid(stamp, stamp, stamp, 0.f));
	assert(Output::currentAid(stamp, stamp, stamp - 250000, 50.f));
	assert(!Output::currentAid(stamp, stamp, stamp - 250001, 50.f));
	assert(!Output::horizontalReference(stamp, 0, 50.f));
	assert(!Output::horizontalReference(stamp, stamp + 1, 50.f));
	assert(Output::horizontalReference(stamp + 508000, stamp, 48.f));
	assert(Output::horizontalReference(stamp + 15000000, stamp, 48.f));
	assert(!Output::horizontalReference(stamp + 15000001, stamp, 48.f));
	assert(!Output::horizontalReference(stamp, stamp, -1.f));

	Modes modes;
	Modes::Nav nav{};
	nav.xy = nav.z = true;
	nav.down_speed = .63; // Supplied by the native PX4 descent planner.
	kty::QuadRateLoop::Sample s{};
	s.time_us = stamp;
	s.cosine = 1.;
	s.applied.collective = 29.;
	kty::QuadRateLoop::Trace out{};
	const auto step = [&](Mode mode, Guidance guidance) {
		s.time_us += T::period_us;
		assert(modes.step(mode, {}, nav, s, 0., out, 0, guidance, 250.));
	};

	for (unsigned i = 0; i < 2 * T::observer_hz && !out.flight.airborne; ++i) {
		if (i >= T::observer_hz) {
			nav.ad = -1.;
			s.up_acceleration = 100.;
		}
		step(Mode::Position, Guidance::Takeoff);
	}

	assert(out.flight.airborne);
	nav.ad = s.up_acceleration = 0.;
	nav.xy = false;
	nav.vn = nav.ve = nav.north = nav.east = NAN;
	for (const auto guidance : {Guidance::VerticalHold, Guidance::Descend}) {
		modes.discardCommand();
		for (unsigned i = 0; i < 12 * T::control_divisor; ++i) {
			step(Mode::Altitude, guidance);
			assert(out.flight.airborne);
			if (out.allocation_time) {
				assert(out.throttle > 0. && out.request.isAllFinite());
			}
		}
		assert(out.allocation_time == s.time_us);
		assert(guidance == Guidance::VerticalHold ? modes.allocationDown() == 0.f : fabsf(modes.allocationDown() - .63f) < 1.e-6f);
	}
	nav = {};
	nav.xy = nav.z = true;
	nav.down_speed = .63; // Supplied by the native PX4 descent planner.
	modes.discardCommand();
	for (unsigned i = 0; i < T::control_divisor; ++i) {
		step(Mode::Position, Guidance::Hold);
	}
	assert(out.flight.airborne && out.throttle > 0. && out.allocation_time == s.time_us);
	// A return from a vertical-only handover cannot issue a new takeoff
	// or insist on airborne landing entry while still on the ground.
	for (auto next : {Guidance::Takeoff, Guidance::Land}) {
		modes.clear();
		s.applied = {};
		s.gyro(0) = .15;
		s.tilt = matrix::Quatd{matrix::Euler<double>{.12, 0., 0.}};
		nav.xy = false;
		for (unsigned i = 0; i < T::control_divisor; ++i) {
			step(Mode::Altitude, next == Guidance::Land ? Guidance::Descend : Guidance::VerticalHold);
		}
		nav.xy = true;
		modes.discardCommand();
		for (unsigned i = 0; i < T::control_divisor * 8; ++i) {
			step(Mode::Position, next);
			assert(!out.flight.airborne && out.throttle == 0. && out.request.norm() == 0.);
		}
	}
	// A temporary Hold while still in AUTO_TAKEOFF is not a mode exit.
	// Exercise both a single live observation and a full control period.
	for (unsigned loss : {1u, unsigned(T::control_divisor)}) {
		modes.clear();
		nav = {};
		nav.xy = nav.z = nav.takeoff_selected = true;
		nav.takeoff_stamp = s.time_us;
		s.gyro.zero();
		s.tilt = {};
		s.applied.collective = 29.;

		for (unsigned i = 0; i < 4 * T::control_divisor; ++i) {
			step(Mode::Position, Guidance::Takeoff);
		}

		assert(!modes.airborne() && out.height.mode == kty::HeightControl::Command::Takeoff);
		nav.xy = false;
		modes.discardCommand();
		for (unsigned i = 0; i < loss; ++i) { step(Mode::Altitude, Guidance::VerticalHold); }
		nav.xy = true;
		modes.discardCommand();
		for (unsigned i = 0; i < T::control_divisor; ++i) { step(Mode::Position, Guidance::Hold); }

		for (unsigned i = 0; i < 8 * T::control_divisor; ++i) {
			step(Mode::Position, Guidance::Takeoff);
			assert(!out.flight.airborne && out.throttle == 0. && out.request.norm() == 0.);
		}
	}

	printf("PASS %u/%u heading freshness, propagation, invalid XY, vertical hold, descend and recovery\n",
	       T::observer_hz, T::control_hz);
}
