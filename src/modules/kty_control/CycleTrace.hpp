#pragma once

#include <cmath>
#include <px4_platform_common/atomic.h>
#include <uORB/topics/kty_cycle_trace.h>

namespace kty
{
// Diagnostic image only. One producer on INS2 and one consumer on lp_default.
// Static lifetime: neither module holds a pointer into the other module.
// Record even empty/rejected timer slots. No clock lookup, allocation, lock,
// uORB or retry inside the producer. A full queue drops an entire new packet.
class CycleTrace
{
public:
	using Packet = kty_cycle_trace_s;
	enum class Result : uint8_t {
		NotAttempted, Inactive, PilotCross, HandoverFailed, RouteCross, SkipExpired,
		NoFreshInput, Observer, Overdue, AirSkip, RampSkip, BeforeArm, Future,
		Expired, PublishFailed, Sent
	};

	enum Flag : uint16_t {
		Observed = 1, Candidate = 2, Published = 4, Late = 8, Stopped = 16,
		Airborne = 32, Missing = 64, Known = 128, Causal = 256, Receipt = 512,
		Missed = 1024, Gap = 2048, Idle = 4096, VelocityOnly = 8192,
		FreeFlight = 16384, LearningInput = 32768
	};

	void begin(uint64_t tick, bool missed)
	{
		if (!_segment) { _segment = tick; }
		if (_index == 0) {
			const unsigned head = _head.load();
			if (head - _tail.load() >= depth) {
				_current = nullptr;
			} else {
				_current = &_packets[head % depth];
				_current->segment = _segment;
				_current->count = slots;
				_current->first = _sequence;
				_current->lost = _lost;
			}
		}

		++_sequence;
		if (!_current) {
			++_lost;
		} else {
			_current->tick[_index] = tick;
			_current->flags[_index] = missed ? Missed : 0;
		}
	}

	// Capture before output can discard/replace a candidate. The published
	// pair (if any) is recorded separately. Non-candidate targets are held.
	template<typename Sample, typename Trace, typename Nav, typename Pilot, typename Command>
	void observe(const Sample &s, const Trace &t,
		     const Nav &nav, const Pilot &pilot, double yaw,
		     uint64_t entered, uint64_t pilot_time, uint8_t mode, uint8_t guidance,
		     uint8_t nav_state, Command command)
	{
		if (!_current) { return; }
		auto &p = *_current;
		const unsigned i = _index;
		const auto &a = t.allocation;
		const auto &h = t.height;
		const auto &b = t.axes[2];
		const bool receipt = !s.stopped && !a.missing && a.sample && a.completed;
		p.flags[i] |= Observed | (t.allocation_time == s.time_us ? Candidate : 0)
			      | (s.late_bin ? Late : 0) | (s.stopped ? Stopped : 0)
			      | (t.flight.airborne ? Airborne : 0) | (t.drive_missing ? Missing : 0)
			      | (t.drive_known ? Known : 0) | (t.causal_drive ? Causal : 0)
			      | (receipt ? Receipt : 0) | (nav.velocity_only ? VelocityOnly : 0)
			      | (s.free_flight ? FreeFlight : 0) | (s.learning ? LearningInput : 0);
		p.gyro_end[i] = s.measurement;
		p.accel_end[i] = s.accel_end;
		p.entered[i] = entered;
		p.pilot_time[i] = pilot_time;
		p.mode[i] = mode;
		p.guidance[i] = guidance;
		p.nav[i] = nav_state;
		p.z_cmd[i] = mode && !s.stopped && t.allocation_time == s.time_us ? uint8_t(command) : UINT8_MAX;
		p.z_next[i] = uint8_t(h.mode);
		p.yaw_next[i] = uint8_t(t.tracking.yaw_mode);
		p.stick_z[i] = float(pilot.throttle);
		p.stick_yaw[i] = float(pilot.yaw);
		p.up[i] = nav.z ? float(-100. * nav.down) : NAN;
		p.vz[i] = nav.z || nav.velocity_only ? float(-100. * nav.vd) : NAN;
		p.az[i] = float(s.up_acceleration);
		p.tilt_cos[i] = float(s.cosine);
		p.ref_z[i] = float(h.trajectory.value);
		p.ref_v[i] = float(h.trajectory.first);
		p.ref_a[i] = float(h.trajectory.second);
		p.goal_v[i] = float(h.velocity);
		p.goal_a[i] = float(h.acceleration);
		p.boost[i] = float(h.boost);
		p.jerk[i] = float(h.diagnostic_jerk);
		p.error[i] = float(h.error);
		p.z_throttle[i] = float(h.throttle);
		p.gain[i] = float(t.vertical.gain);
		p.eso_a[i] = float(t.vertical.acceleration);
		p.drive[i] = float(t.predicted_drive);
		p.force[i] = float(t.vertical.force);
		p.tau[i] = float(t.prediction_tau);
		p.gyro[i] = float(s.gyro(2));
		p.yaw[i] = float(yaw);
		p.rate[i] = float(b.rate);
		p.disturbance[i] = float(b.disturbance);
		p.filtered[i] = float(b.filtered);
		p.power[i] = float(b.power);
		p.goal_rate[i] = float(t.tracking.rate(2));
		p.goal_accel[i] = float(t.tracking.acceleration(2));
		p.effectiveness[i] = float(t.effectiveness(2));
		p.request[i] = float(t.request(2));
		p.throttle[i] = float(t.throttle);
		p.owner[i] = a.sample;
		p.completed[i] = a.completed;
		p.fb_z[i] = receipt ? float(a.collective) : NAN;
		p.fb_yaw[i] = receipt ? float(a.realized(2)) : NAN;
	}

	void result(Result code)
	{
		if (_current) { _current->result[_index] = uint8_t(code); }
	}

	void published(uint64_t stamp, bool idle, float collective, double yaw, float scale)
	{
		if (!_current) { return; }
		result(Result::Sent);
		_current->flags[_index] |= Published | (idle ? Idle : 0);
		_current->sent[_index] = stamp;
		_current->sent_z[_index] = 100.f * collective;
		_current->sent_yaw[_index] = float(yaw) * scale; // bounded FLU demand, not torque
	}

	void finish(uint64_t arm, unsigned generation, unsigned status, bool gap, unsigned clears, uint64_t now)
	{
		if (_current) {
			_current->arm[_index] = arm;
			_current->generation[_index] = generation;
			_current->clears[_index] = clears;
			_current->status[_index] = uint8_t(status);
			_current->flags[_index] |= gap ? Gap : 0;
			_current->finish[_index] = now;
		}

		if (++_index == slots) {
			_index = 0;
			if (_current) { _head.store(_head.load() + 1u); }
		}
	}

	// Best effort only. A missing terminal packet never proves a complete run.
	// The consumer may still own older packets when the controller restarts.
	void close()
	{
		const unsigned head = _head.load();
		if (_segment && head - _tail.load() < depth) {
			auto &p = _packets[head % depth];
			p.segment = _segment;
			if (!_index || !_current) {
				p.first = _sequence;
				p.lost = _lost;
			}
			p.count = _current ? _index : 0;
			_head.store(head + 1u);
		}
		_segment = 0;
		_index = _sequence = _lost = 0;
		_current = nullptr;
	}

	// At most two packets per 4 ms wake, after the existing model publication.
	// A failed publish advances the queue and is visible on the next packet.
	template<typename Clock, typename Publisher>
	void drain(Clock now, Publisher &pub)
	{
		for (unsigned n = 0; n < 2; ++n) {
			const unsigned tail = _tail.load();
			if (tail == _head.load()) { break; }
			auto &p = _packets[tail % depth];
			p.timestamp = now();
			p.errors = _errors;
			if (!pub.publish(p)) { ++_errors; }
			// Invalidate even unobserved fields before returning the slot.
			static const Packet empty{};
			p = empty;
			_tail.store(tail + 1u);
		}
	}

private:
	static constexpr unsigned slots = 4, depth = 8;
	Packet _packets[depth]{};
	px4::atomic<unsigned> _head{0}, _tail{0};
	Packet *_current{};
	uint64_t _segment{};
	unsigned _sequence{}, _index{}, _lost{}, _errors{};
};

extern CycleTrace cycle_trace;
}
