#include "../NavigationCycle.hpp"
#include "../MagneticInputs.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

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

	// Adjacent gyro windows need not have equal widths. Each signed
	// force impulse must contribute two halves, not two different weights.
	for (double skew : {-.0001, .0001}) {
		state = {};
		for (unsigned i = 0; i <= 1000; ++i) {
			const double force = (i % 2) ? -1. : 2.;
			const matrix::Vector3d body{force, force, -9.80665 - force};
			const double gyro = .0015 + ((i % 2) ? skew : -skew);
			assert(cycle.predictPx4(errors, state, {}, body, gyro, (i % 2) ? .002 : .001));
			if (!i) { state.velocity.zero(); }
		}
		assert(state.velocity.norm() < 1.e-8);
	}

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

	// An independent XYZ report establishes local Up without baro.
	// Holding a report must not re-zero it against a later prediction.
	p.stamp = 300;
	gate.update(300, p);
	gate.relativeZ(true, 50.);
	assert(gate.xy && gate.z);
	gate.update(301, p);
	gate.relativeZ(true, 99.);
	peer = {};
	gate.observe(peer, slot, 1, &past, .00125, errors.gains, 301);
	assert(peer.channel.group == 3 && fabs(peer.channel.position.value(2) - 50.) < .01);

	// After loss, a cached report alone cannot create a new offset.
	gate.relativeZ(false, 0.);
	gate.update(302, p);
	gate.relativeZ(true, 99.);
	assert(gate.xy && !gate.z);
	p.stamp = 400;
	gate.update(400, p);
	gate.relativeZ(true, 99.);
	peer = {};
	gate.observe(peer, slot, 2, &past, .00125, errors.gains, 400);
	assert(peer.channel.group == 3 && fabs(peer.channel.position.value(2) - 99.) < .01);

	// Measured midpoint between two actual gyro writes, including
	// quaternion sign reversal. Reject holes and unbracketed samples.
	GyroHistory align{};
	align.push(1000, {});
	align.push(2000, {});
	align.push(3000, {});
	matrix::Quatf endpoint{matrix::Eulerf{0.f, 0.f, 1.f}};
	for (int i = 0; i < 4; ++i) { endpoint(i) = -endpoint(i); }
	align.push(4000, endpoint);
	matrix::Quatd mid{};
	assert(align.magneticRotation(3000, mid));
	assert(fabs(mid.rotateVector(matrix::Vector3d{1., 0., 0.})(1) - sin(.5)) < 1.e-6);
	assert(!align.magneticRotation(4001, mid));
	assert(!align.magneticRotation(1999, mid));
	align.push(22000, {});
	align.push(24000, {});
	assert(!align.magneticRotation(5000, mid));

	MagneticInputs m{};
	m.ids[0] = 1;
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
	// Pending report: no use of the current orientation on a history miss.
	field.timestamp_sample = 1250100;
	m.update(turned, 1250200, .00125, .5, &history);
	assert(m.slots[0].sample.timestamp_sample != field.timestamp_sample && m.slots[0].stale);
	history.push(1250000, {});
	history.push(1250100, {});
	m.update(turned, 1250300, .00125, .5, &history);
	assert(m.slots[0].sample.timestamp_sample == field.timestamp_sample);
	assert(fabs(m.slots[0].measured(1)) < 1.e-9);
	vehicle_status_s status{};
	status.timestamp = 1250300;
	status.arming_state = vehicle_status_s::ARMING_STATE_DISARMED;
	MagneticInputs::Startup startup{};
	assert(startup.check(m.slots, {}, turned, 1250300, status, true) == MagneticInputs::Startup::Ready);
	puts("PASS hold inputs: impulse, relative Z admission, XY continuity, magnetic sample attitude / expiry");
}
