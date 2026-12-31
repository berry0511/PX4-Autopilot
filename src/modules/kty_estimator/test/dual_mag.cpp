#include "../MagneticInputs.hpp"
#include "../HeadingNotice.hpp"
#include <cassert>
#include <cstdio>

int main()
{
	kty::MagneticInputs m{};
	assert(m.valid(false) && m.valid(true));
	m.reports[0].device_id = 527633;
	m.reports[0].timestamp_sample = 500000;
	m.reports[0].magnetometer_ga[0] = .45f;
	m.update({}, 500000, .00125, .5);
	assert(!m.slots[0].sample.device_id); // No implicit report-zero fallback.
	m.automatic[2] = 527633;
	m.update({}, 500000, .00125, .5);
	assert(m.slots[2].sample.device_id == 527633);
	m.reset();
	m.ids[0] = 527633;
	m.ids[1] = 0xf3001b;
	assert(m.valid(false) && !m.valid(true));
	m.ids[2] = m.ids[1];
	assert(!m.valid(false));
	m.ids[2] = 0;
	auto &e = m.reports[0];
	auto &b = m.reports[1];
	e.device_id = m.ids[1];
	b.device_id = m.ids[0];
	e.magnetometer_ga[0] = b.magnetometer_ga[0] = .45f;
	e.timestamp_sample = b.timestamp_sample = 1000000;
	m.blocked = 2;
	m.update({}, 1000000, .00125, .5);
	assert(!m.slots[1].sample.device_id && m.slots[0].sample.device_id == b.device_id);
	m.blocked = 0;
	e.timestamp_sample += 100000;
	m.update({}, 1250000, .00125, .5);
	assert(m.slots[1].sample.device_id == e.device_id && m.slots[0].sample.timestamp_sample);
	m.update({}, 1250001, .00125, .5);
	assert(m.slots[0].stale && !m.slots[1].stale && m.slots[1].sample.timestamp_sample);
	m.slots[0].initialized = true;
	m.slots[0].score = .8;
	b.timestamp_sample = 1300000;
	m.update({}, 1300000, .00125, .5);
	assert(!m.slots[0].stale && m.slots[0].initialized && m.slots[0].score > .79);
	m.reports[2] = e;
	m.update({}, 1300001, .00125, .5);
	assert(!m.slots[1].sample.timestamp_sample);
	m.reports[2] = {};
	m.update({}, 1300002, .00125, .5);
	assert(!m.slots[1].sample.timestamp_sample); // Duplicate cleared but no new observation.
	e.timestamp_sample = 1300003;
	m.update({}, 1300003, .00125, .5);
	assert(m.slots[1].sample.timestamp_sample == 1300003);
	e.timestamp_sample = 1400000;
	m.update({}, 1300004, .00125, .5);
	assert(!m.slots[1].sample.timestamp_sample);
	using H = kty::HeadingNotice;
	using V = vehicle_status_s;
	V v{};
	H h{};
	v.nav_state_user_intention = v.nav_state = V::NAVIGATION_STATE_POSCTL;
	auto step = [&](uint64_t t, bool aid) {
		v.timestamp = t;
		return h.update(t, v, aid, aid);
	};
	assert(step(1, false) == H::None);
	v.arming_state = V::ARMING_STATE_ARMED;
	v.armed_time = 10;
	assert(step(20, false) == H::None);
	assert(step(1000019, false) == H::None);
	assert(step(1000020, false) == H::Lost);
	assert(step(1200020, false) == H::None);
	v.nav_state = V::NAVIGATION_STATE_ALTCTL;
	v.failsafe = true;
	assert(step(1300000, false) == H::Altitude);
	assert(step(1400000, true) == H::None);
	v.nav_state = V::NAVIGATION_STATE_DESCEND;
	assert(step(1500000, false) == H::Descend);
	v.nav_state = V::NAVIGATION_STATE_POSCTL;
	v.failsafe = false;
	assert(step(1700000, true) == H::None);
	assert(step(2700000, true) == H::Recovered);
	assert(step(2800000, true) == H::None);
	v.nav_state = v.nav_state_user_intention = V::NAVIGATION_STATE_ALTCTL;
	assert(step(2900000, true) == H::None);
	puts("PASS explicit IDs, blocked role, stale, duplicate, future, loss, fallback, descend, recovery, manual mode");
}
