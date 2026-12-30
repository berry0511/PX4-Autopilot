#include "../MagneticInputs.hpp"
#include "../MagneticPeak.hpp"
#include <uORB/topics/kty_mag_status.h>
#include <cassert>
#include <cstdio>

int main()
{
	kty::GyroHistory history{};
	history.push(1000, {});
	history.push(2000, {});
	kty::MagneticInputs fields{};
	fields.ids[1] = 42;
	auto &m = fields.reports[0];
	m.device_id = 42;
	m.magnetometer_ga[0] = .5f;
	m.timestamp_sample = 2000;
	fields.update({}, 2000, .001, .5, &history);
	auto &s = fields.slots[1];
	assert(!s.pending_stamp && s.sample.timestamp_sample == 2000);
	history.push(3000, {});
	m.timestamp_sample = 2900;
	fields.update({}, 3000, .001, .5, &history);
	assert(s.pending_stamp == 2900 && s.sample.timestamp_sample == 2000);

	kty::MagneticPeak peak{};
	peak.observe(2000, 1000, 990, 42, 0, s.tracker.value, {}, 0., 0.);
	peak.observe(3000, 1000, 990, 42, 0, s.tracker.value, {}, .0001, .1);
	peak.scored(3000, s.pending_stamp, history.latest()->time_us, s.sample.timestamp_sample, 1,
		    -.01, .01, -.009, .1, -2., .1);
	peak.selected(3000, true, 1, -1);
	history.push(4000, {});
	fields.update({}, 4000, .001, .5, &history);
	assert(!s.pending_stamp && s.sample.timestamp_sample == 2900);
	peak.observe(4000, 1000, 990, 42, 0, s.tracker.value, {}, 0., .01);
	peak.scored(4000, 0, 4000, 2900, -1, 0., 0., 0., 0., .5, .01);
	peak.selected(4000, false, -1, 1);
	kty_mag_status_s d{};
	peak.report(d);
	assert(d.peak_sample == 3000 && d.peak_pending == 2900 && d.peak_accepted == 2000 && d.peak_history == 2000);
	assert(d.peak_selected_before == 1 && d.peak_selected_after == -1 && d.peak_score == -2.f);
	assert(d.score_ticks == 2 && d.wait_ticks == 1 && d.wait_losses == 1 && d.wait_expansions == 1);
	peak.report(d);
	assert(!d.score_ticks && !d.wait_ticks && !d.peak_sample && !d.peak_pending && !std::isfinite(d.peak_score));
	puts("PASS gyro wait, stale stamp isolation, peak context, loss and report reset");
}
