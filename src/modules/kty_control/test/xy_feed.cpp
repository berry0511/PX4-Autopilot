#include "../HorizontalControl.hpp"
#include <cassert>
#include <initializer_list>

int main()
{
	using XY = kty::HorizontalControl;
	using Cmd = XY::Command;
	XY x;
	XY::Input input{};
	XY::Output output{};
	input.feed_velocity = {25., -40.};
	input.feed_acceleration = {60., -80.};
	input.goal = input.position = {42., -100.};
	input.velocity = input.feed_velocity;

	for (Cmd command : {Cmd::OffboardPosition, Cmd::OffboardVelocity}) {
		input.command = command;
		assert(x.advance(input, true, 1., .8, output));
		const auto scale = command == Cmd::OffboardPosition ? 1. : .5;
		assert((output.velocity - input.velocity).norm() == 0.);
		assert((output.acceleration - input.feed_acceleration * scale).norm() == 0.);
		const auto held = output;
		XY::Input next{};
		next.command = Cmd::Continue;
		next.position = input.position;
		next.velocity = input.velocity;
		assert(x.advance(next, true, 1., -.5, output));
		assert(output.mode == command && (output.acceleration - held.acceleration).norm() == 0.);
	}

	input.command = Cmd::OffboardPosition;
	input.goal = {120., -20.};
	assert(x.advance(input, false, 1., 0., output));
	assert(output.mode == input.command && output.tilt.norm() == 0.);
	input.command = Cmd::Continue;
	assert(x.advance(input, true, 1., 0., output));
	assert((output.acceleration - input.feed_acceleration).norm() == 0.);
	input.command = Cmd::LockFast;

	for (int i = 0; i < 400; ++i) {
		assert(x.advance(input, true, 1., 0., output));
		input.command = Cmd::Continue;
	}

	assert(output.mode == Cmd::Position);
	input.command = Cmd::OffboardVelocity;
	input.feed_acceleration(1) = NAN;
	assert(!x.advance(input, true, 1., 0., output));
	input.feed_acceleration.zero();
	input.feed_velocity(0) = INFINITY;
	assert(!x.advance(input, true, 1., 0., output));
}
