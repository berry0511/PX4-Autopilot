#pragma once

#include <lib/kty/Timing.hpp>
#include "PilotModes.hpp"

namespace kty
{
// Observer-only rate conversion. PX4 has already calibrated and integrated each
// sensor (including gyro coning). Treat its increment as uniform over its own
// measured interval. Never extrapolate, advance on wall time or publish IMU.
class ImuGrid
{
public:
	static constexpr unsigned period = Timing::period_us;
	static constexpr unsigned max_age = Timing::pair_age_us;
	using Nav = PilotModes::Nav;
	struct Pose {
		matrix::Quatd q{};
		Nav nav{};
	};
	struct Bin {
		uint64_t end{};
		matrix::Vector3d angle{}, velocity{};
		Pose pose{};
		bool history_only{};
		bool superseded{}; // a newer complete bin is already covered
	};

	enum class Fault { Input, Continuity, Coverage, Deadline };
	Fault fault() const { return _fault; } // Only meaningful on code 8.
	void clear() { _start = 0; }

	// Reserve execution time *inside* the hard publication deadline. Not
	// a guarantee: output() independently checks the clock after computing.
	static constexpr unsigned commit_budget = 250;
	static_assert(commit_budget < max_age, "positive control window");
	static bool observerOnly(uint64_t end, uint64_t now)
	{
		return end > now || now - end > max_age - commit_budget;
	}

	// Bound consecutive skipped slots by the last actual publication,
	// never an internal candidate. Route outages through timing reanchor,
	// not an algorithm error that would reset the flight phase.
	static constexpr uint64_t progress_limit = 3 * period * Timing::control_divisor + max_age;
	unsigned checkProgress(uint64_t now, uint64_t sent)
	{

		if (sent && now >= sent && now - sent >= progress_limit) {
			_fault = Fault::Deadline;
			return fail(8);
		}

		return 0;
	}

	// The first pose anchors interpolation. Discard partial coverage on either
	// side of this new epoch, including any data preceding a mode/reset edge.
	template<typename IMU, typename Consumer>
	unsigned push(const IMU &imu, uint64_t accel_end, const Pose &pose, uint64_t now, Consumer consume)
	{
		_fault = Fault::Input;
		const uint64_t g = imu.timestamp_sample;
		const uint64_t a = accel_end;
		const unsigned gd = imu.delta_angle_dt;
		const unsigned ad = imu.delta_velocity_dt;

		if (!g || !a || g > now || a > now || now - g > max_age || now - a > max_age
		    || !gd || !ad || gd >= g || ad >= a
		    || imu.delta_angle_clipping || imu.delta_velocity_clipping
		    || !matrix::Vector3f{imu.delta_angle}.isAllFinite() || !matrix::Vector3f{imu.delta_velocity}.isAllFinite()) {
			return fail(8);
		}

		// Duration is not transport age. Exact adjacency, bounded bin
		// coverage and the deadline below constrain real integrated data.
		if (!_start) {
			_start = g > a ? g : a;
			_index = 0;

			for (auto &bin : _bins) { bin = {}; }

		} else {
			// Exact adjacency on EACH clock. Never smear a skipped interval
			// over the following bin or double-count an overlapping integral.
			_fault = Fault::Continuity;

			if (g - gd != _gyro || a - ad != _accel) { return fail(8); }

			_fault = Fault::Coverage;

			if (!add(imu.delta_angle, g, gd, &pose) || !add(imu.delta_velocity, a, ad, nullptr)) {
				return fail(8);
			}
		}

		_last = pose;
		_gyro = g;
		_accel = a;

		// Sensor clocks are asynchronous. A complete bin may trail fresh
		// endpoints by a fraction of a period, even as the only bin in
		// this batch. Keep the original oldest-bin limit; only the observer
		// can consume that history. The control loop bounds missed slots.
		const uint64_t covered = g < a ? g : a;
		const unsigned due = covered > _start ? (covered - _start) / period : 0;

		_fault = Fault::Deadline;

		if (due && now - (_start + period) > max_age + period) {
			return fail(8);
		}

		_fault = Fault::Coverage;

		for (unsigned i = 0; i < due; ++i) {
			auto &bin = _bins[_index];

			if (bin.end != _start + period) { return fail(8); }

			bin.superseded = i + 1 < due;
			bin.history_only = now - bin.end > max_age;

			if (!consume(bin)) { return fail(7); }

			bin = {};
			_index = (_index + 1) % capacity;
			_start += period;
		}

		return 0;
	}

private:
	unsigned fail(unsigned code)
	{
		clear();
		return code;
	}

	// At a gyro bin boundary the prior and current pose bracket the
	// boundary. Interpolate on the short quaternion arc, not across yaw wrap.
	Pose interpolate(const Pose &p, double t, bool endpoint) const
	{
		Pose out{};
		const auto &u = _last.q;
		const auto &v = p.q;
		const double w = u.dot(v) < 0. ? -t : t;

		for (int i = 0; i < 4; ++i) { out.q(i) = u(i) * (1. - t) + v(i) * w; }

		out.q.normalize();
		// An exact right endpoint needs no earlier nav sample. In
		// particular, 0 * NaN must not poison newly acquired axes.
		if (endpoint) {
			out.nav = p.nav;
			return out;
		}

		const auto &x = _last.nav;
		const auto &y = p.nav;
		const auto mix = [t](double l, double r) { return (1. - t) * l + t * r; };
		out.nav = {mix(x.north, y.north), mix(x.east, y.east), mix(x.vn, y.vn), mix(x.ve, y.ve),
			   mix(x.down, y.down), mix(x.vd, y.vd), mix(x.ad, y.ad), x.xy && y.xy, x.z && y.z};
		return out;
	}

	bool add(const float *delta, uint64_t end, unsigned dt, const Pose *pose)
	{
		const uint64_t begin = end - dt;
		uint64_t cursor = begin < _start ? _start : begin;

		while (cursor < end) {
			const unsigned offset = (cursor - _start) / period;

			if (offset >= capacity) { return false; }

			auto &bin = _bins[(_index + offset) % capacity];
			const uint64_t edge = _start + (offset + 1) * period;
			const uint64_t stop = end < edge ? end : edge;
			const double fraction = double(stop - cursor) / dt;
			auto &sum = pose ? bin.angle : bin.velocity;

			for (int i = 0; i < 3; ++i) { sum(i) += double(delta[i]) * fraction; }

			if (pose && stop == edge) {
				bin.end = edge;
				bin.pose = interpolate(*pose, double(edge - begin) / dt, edge == end);
			}

			cursor = stop;
		}

		return true;
	}

	static constexpr unsigned capacity = 6;
	Fault _fault{Fault::Input};
	Bin _bins[capacity]{};
	Pose _last{};
	uint64_t _start{}, _gyro{}, _accel{};
	unsigned _index{};
};
}
