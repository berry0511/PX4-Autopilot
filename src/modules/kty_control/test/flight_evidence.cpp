#include <initializer_list>
#include <cassert>
#include <lib/kty/FlightEvidence.hpp>
#include <lib/kty/Timing.hpp>

int main()
{
	constexpr uint64_t dt = kty::Timing::period_us * kty::Timing::control_divisor;
	constexpr uint64_t arm = 1000000;
	constexpr uint64_t now = arm + 200000;
	kty_flight_state_s s{};
	s.timestamp = now;
	s.timestamp_sample = now - dt;
	s.lift_time = s.timestamp_sample;
	s.airborne = true;
	assert(!kty::confirmedLift(now, arm, 0, 0, s));
	s.lift_confirmed = true;
	assert(kty::confirmedLift(now, arm, 0, 0, s));
	assert(!kty::confirmedLift(now, arm, 0, now - dt, s));
	assert(!kty::confirmedLift(now, arm, now - dt, arm + dt, s));
	assert(kty::confirmedLift(now, arm, now - 2 * dt, arm + dt, s));
	assert(!kty::confirmedLift(now, now - dt, 0, 0, s));
	assert(!kty::confirmedLift(now - 1, arm, 0, 0, s));
	assert(!kty::confirmedLift(now + 50001, arm, 0, 0, s));
	s.lift_time = arm;
	assert(!kty::confirmedLift(now, arm, 0, 0, s));
	s.lift_time = now;
	assert(!kty::confirmedLift(now, arm, 0, 0, s));
	s.lift_time = now - 3 * dt;
	assert(!kty::confirmedLift(now, arm, now - 2 * dt, arm + dt, s));
	s.landing_idle = true;
	assert(!kty::confirmedLift(now, arm, 0, 0, s));

	// A one-sample landing can be shorter than a Commander poll. Count
	// it once, ignore the previous lift and wait for a genuinely new one.
	kty::FlightClock pulse{};
	using Event = kty::FlightClock::Event;
	s.landing_idle = false;
	s.lift_time = now - dt;
	assert(!pulse.observe(now, arm, false, s) && pulse.event == Event::Lift);
	assert(!pulse.observe(now + dt, arm, true, s) && pulse.event == Event::Land);
	s.timestamp = s.timestamp_sample = now + 2 * dt;
	assert(!pulse.observe(now + 2 * dt, arm, false, s) && pulse.event == Event::None);
	s.lift_time = s.timestamp = s.timestamp_sample = now + 3 * dt;
	assert(!pulse.observe(now + 3 * dt, arm, false, s) && pulse.event == Event::Lift);
	assert(!pulse.observe(now + 4 * dt, arm, false, s) && pulse.event == Event::None);
	assert(pulse.observe(now + 5 * dt, 0, true, s) == 4 * dt && pulse.event == Event::None);

	// A MAX edge may lead native release. Require the latest sample to
	// still confirm it on release; never resurrect a retired flight.
	kty::FlightClock early{};
	assert(!early.observe(arm, arm, true, {}) && early.event == Event::None);
	s.lift_time = s.timestamp_sample = s.timestamp = now;
	assert(!early.observe(now, arm, true, s) && early.event == Event::None);
	s.timestamp_sample = s.timestamp = now + dt;
	assert(!early.observe(now + dt, arm, true, s) && early.event == Event::None);
	s.timestamp_sample = s.timestamp = now + 2 * dt;
	assert(!early.observe(now + 2 * dt, arm, false, s) && early.event == Event::Lift);
	assert(!early.observe(now + 3 * dt, arm, true, s) && early.event == Event::Land);
	s.timestamp_sample = s.timestamp = now + 4 * dt;
	assert(!early.observe(now + 4 * dt, arm, false, s) && early.event == Event::None);
	assert(!early.observe(now + 5 * dt, arm, true, s) && early.event == Event::None);
	s.lift_time = s.timestamp_sample = s.timestamp = now + 6 * dt;
	assert(!early.observe(now + 6 * dt, arm, true, s) && early.event == Event::None);
	s.timestamp_sample = s.timestamp = now + 7 * dt;
	assert(!early.observe(now + 7 * dt, arm, false, s) && early.event == Event::Lift);
	assert(early.observe(now + 8 * dt, 0, true, {}) == 5 * dt);

	kty::FlightClock c{};
	assert(!c.update(arm, arm, true, 0));
	assert(!c.update(arm + dt, arm, false, 0));
	assert(!c.update(arm + 2 * dt, arm, true, 0));
	assert(!c.update(now, arm, false, now - dt));
	assert(!c.update(now + dt, arm, true, now - dt));
	assert(!c.update(now + 2 * dt, arm, false, now - dt));
	assert(!c.start);
	assert(!c.update(now + 5 * dt, arm, false, now + 4 * dt));
	assert(!c.update(now + 9 * dt, arm, true, now + 4 * dt));
	assert(c.update(now + 30 * dt, 0, true, 0) == 7 * dt);
	assert(!c.update(now + 31 * dt, 0, true, 0));
	assert(!c.update(now + 33 * dt, now + 32 * dt, false, now + 4 * dt));
	assert(!c.start);
	assert(!c.update(now + 34 * dt, 0, true, 0));

	assert(kty::liveThrust(now, arm, now - dt, now, -0.f));
	for (float f : {NAN, INFINITY, .1f, -1.01f}) {
		assert(!kty::liveThrust(now, arm, now - dt, now, f));
	}
	assert(!kty::liveThrust(now, arm, 0, now, 0.f));
	assert(!kty::liveThrust(now, arm, arm, now, 0.f));
	assert(!kty::liveThrust(now, arm, now - 100000, now, 0.f));
	assert(!kty::liveThrust(now, arm, now, now + dt, 0.f));
	assert(!kty::liveThrust(now, arm, now, now - dt, 0.f));
	vehicle_local_position_s p{};
	assert(kty::descentConsistent(p, .3f, false));
	assert(!kty::descentConsistent(p, .3f, true));
	p.v_z_valid = true;
	assert(!kty::descentConsistent(p, .3f, false));
	p.v_z_valid = false;
	p.dist_bottom_valid = true;
	for (float h : {NAN, -1.f, 1.f, 20.f}) {
		p.dist_bottom = h;
		assert(!kty::descentConsistent(p, .3f, false));
	}
	p.dist_bottom = .05f;
	p.z_valid = true;
	p.z_deriv = -.5f;
	assert(!kty::descentConsistent(p, .3f, false));
	p.z_deriv = 0.f;
	assert(kty::descentConsistent(p, .3f, false));
	p.v_xy_valid = true;
	p.vx = NAN;
	assert(!kty::descentConsistent(p, .3f, false));
}
