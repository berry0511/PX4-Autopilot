#include "../NavigationCycle.hpp"
#include "../MagneticInputs.hpp"
#include <cassert>
#include <cstdio>

using namespace kty;

int main()
{
	// The two force windows carry equal and opposite net impulse even
	// when the gyro windows are identical. Exercise all three axes.
	NavigationErrors errors{};
	NavigationCycle cycle{};
	cycle.vertical.acquired = cycle.horizontal.acquired = true;
	InertialPrediction state{};
	for (unsigned i = 0; i <= 1000; ++i) {
		const double force = (i % 2) ? -1. : 2.;
		const matrix::Vector3d body{force, force, -9.80665 - force};
		assert(cycle.predictPx4(errors, state, {}, body, .0015, (i % 2) ? .002 : .001));
		if (!i) { state.velocity.zero(); }
	}
	assert(state.velocity.norm() < 1.e-8);
	assert(!cycle.predictPx4(errors, state, {}, {}, .0015, NAN));

	GlobalPvtGate gate{};
	GlobalPvtGate::Packet p{};
	p.readable = p.available = p.xyz = true;
	p.position(2) = 250000.;
	p.interval = .1;
	p.stamp = 100;
	gate.update(100, p);
	gate.relativeZ(false, 50.);
	assert(gate.xy && !gate.z);
	gate.update(101, p);
	gate.relativeZ(true, 50.);
	assert(!gate.z);
	p.stamp = 200;
	gate.update(200, p);
	gate.relativeZ(true, 50.);
	GlobalErrorObserver peer{};
	GlobalSelection::Slot slot{};
	NavigationErrors::Sample past{};
	gate.observe(peer, slot, 1, &past, .00125, errors.gains, 200);
	assert(peer.channel.group == 3 && fabs(peer.channel.position.value(2) - 50.) < .01);
	gate.relativeZ(false, 0.);
	gate.observe(peer, slot, 1, &past, .00125, errors.gains, 201);
	assert(peer.channel.group == 2 && !peer.stability.axis[2].present);

	MagneticInputs m{};
	auto &field = m.reports[0];
	field.device_id = 1;
	field.magnetometer_ga[0] = .5f;
	field.timestamp_sample = 1000000;
	GyroHistory history{};
	history.push(999000, {});
	history.push(1000000, {});
	const matrix::Quatd turned{matrix::Euler<double>{0., 0., 1.}};
	m.update(turned, 1001000, .00125, .5, &history);
	for (unsigned i = 1; i <= 190; ++i) {
		m.update(turned, 1001000 + 1250 * i, .00125, .5, &history);
	}
	assert(fabs(m.slots[0].tracker.value(1)) < 1.e-9);
	m.update(turned, 1250001, .00125, .5, &history);
	assert(m.slots[0].stale);
	puts("PASS hold inputs: impulse, relative Z admission, XY continuity, magnetic sample attitude / expiry");
}
