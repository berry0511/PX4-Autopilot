#pragma once
#include "../kty_estimator/PositionSelection.hpp"
#include "../kty_estimator/PositionTrack.hpp"
#include "AttitudeReplay.hpp"
#include "../kty_estimator/GyroHistory.hpp"

namespace kty
{
// Tracking-phase ground replay. The native PositionTrack state and ring
// layout are shared; the arithmetic is deliberately isolated from live code.
struct PositionReplay {
	using Vec = matrix::Vector3d;
	static constexpr int first = 6;
	struct Input {
		uint64_t session{}, receipt{};
		uint8_t type{};
		double delay{};
		Vec velocity_enu{};

		Input() = default;
		Input(uint64_t epoch, uint64_t stamp, bool xyz, double target, const Vec &v) :
			session(epoch), receipt(stamp), type(xyz ? 18 : 16), delay(target), velocity_enu(v) {}

		static bool supported(int code)
		{
			return (code >= 8 && code <= 10) || (code >= 16 && code <= 18);
		}

		// MAX Position_Sensor_DataType. Do not treat position-only,
		// non-AC or heading-relative reports as ENU velocity.
		static Input fromEnu(uint64_t epoch, uint64_t stamp, int data_type, int frame, double latency,
				     double period, const Vec &v)
		{
			if (frame != 0 || !supported(data_type) ||
			    !(period >= 0.) || !std::isfinite(period) || !std::isfinite(latency)) {
				return {};
			}
			Input r{epoch, stamp, false, ::fma(.5, period, latency), v};
			r.type = static_cast<uint8_t>(data_type);
			return r;
		}
	};

	static void bounds(double alpha, double value, double &lo, double &hi)
	{
		lo = value < lo ? value : ::fma(alpha, value - lo, lo);
		hi = value > hi ? value : ::fma(alpha, value - hi, hi);
	}
	struct Gravity {
		Vec last{}, low{}, high{};
		double span{}, length_min{-10.}, length_max{10.};
		bool initialized{};
		double update(const matrix::Vector3d &error, double length_cm_s2, double dt, double frequency)
		{
			if (!(length_cm_s2 > 0.7 * 980.665)) {
				return -1000.;
			}

			const double alpha = 0.8 * dt;
			if (!initialized) {
				last = error;
				initialized = true;
			}

			const auto rate = (error - last) * frequency;
			last = error;

			for (int i = 0; i < 3; ++i) {
				bounds(alpha, rate(i), low(i), high(i));
			}

			const double width = sqrt(replay::dot(high - low, high - low));
			const double change = frequency * (width - span);
			span = width;
			bounds(alpha, length_cm_s2 - 980.665, length_min, length_max);
			const double a = change * (180. / M_PI) * 5.;
			const double b = width * (180. / M_PI) * 5.;
			const double c = length_max - length_min;
			return 1. - (::fma(c, c, ::fma(b, b, a * a)));
		}
	};
	struct Track : PositionTrack {
		uint8_t type{};
		// Resolve immediately before advance(), using this slot's pre-tick state.
		// Compose the current FLU correction with the integral at the previous smoothed delay.
		// Only covered samples are eligible; never substitute the latest attitude.
		Input resolve(uint64_t now, double dt, uint64_t session, uint64_t receipt, int code, int frame,
			      double latency, double period, const Vec &velocity, double slam_yaw,
			      const replay::Grid &grid, const GyroHistory &ring, const replay::Q &joint) const
		{
			if (frame != 0 && frame != 1 && frame != 4 && frame != 5) {
				return {};
			}
			auto r = Input::fromEnu(session, receipt, code, 0, latency, period, velocity);
			if (!r.session || !receipt || receipt < session || receipt > now || !velocity.isAllFinite() ||
			    !(dt > 0.) || !std::isfinite(dt) || !(r.delay >= 0.) || !std::isfinite(r.delay)) {
				return {};
			}
			if (!frame) {
				return r;
			}
			// Registration and held packets never consume a velocity sample.
			if (epoch != session || code != type || receipt <= stamp || now < started) {
				r.velocity_enu.zero();
				return r;
			}
			double angle = slam_yaw;
			if (frame != 4) {
				const auto *past = ring.lookup(delay, 1. / dt);
				if (!past || !joint.isAllFinite() || !(joint.norm_squared() > 0.)) {
					return {};
				}
				const auto &v = past->rotation;
				const auto q = replay::product(joint, {v(0), v(1), -v(2), -v(3)});
				if (!q.isAllFinite()) {
					return {};
				}
				const double xy = ::fma(q(0), q(3), q(1) * q(2));
				angle = atan2(xy + xy, 1. - 2. * ::fma(q(2), q(2), q(3) * q(3)));
			}
			double sn, cs;
			replay::circle(angle, grid, sn, cs);
			r.velocity_enu(0) = ::fma(velocity(0), cs, -velocity(1) * sn);
			r.velocity_enu(1) = ::fma(velocity(0), sn, velocity(1) * cs);
			return r.velocity_enu.isAllFinite() ? r : Input{};
		}

		// Two rounded divisions, not a multiplication by a folded reciprocal.
		static double divide(double a, double b)
		{
			volatile double divisor = b;
			volatile double result = a / divisor;
			return result;
		}
		void advance(uint64_t now, double dt, double gain, uint64_t session, uint64_t receipt, uint8_t data_type,
			     double target, const matrix::Vector3d &velocity)
		{
			if (!Input::supported(data_type) || !session || !receipt || receipt < session || receipt > now ||
			    !velocity.isAllFinite() ||
			    !(dt > 0. && gain > 0. && target >= 0.) || !std::isfinite(target)) {
				*this = {};
				return;
			}

			if (session != epoch || data_type != type || receipt < stamp || now < started) {
				*this = {};
				epoch = session;
				type = data_type;
				xyz = type == 10 || type == 18;
				started = now;
				stamp = receipt;
				delay = target;
				return;
			}

			delay = ::fma(.1 * dt, target - delay, delay);
			acceleration.zero();

			if (receipt != stamp) {
				if (count) {
					// Impulse per IMU tick, not a finite difference at GNSS frequency.
					acceleration = (velocity - previous) * (1. / dt);
				}

				previous = velocity;
				stamp = receipt;

				if (count < 3) {
					++count;
					started = now;
					return;
				}
			}

			if (count < 3) {
				return;
			}

			// +47b8 clears Z; +4828 clears X/Y. A type change has
			// already discarded all three axes, including higher states.
			const bool z_only = type == 9 || type == 17;
			if (z_only) {
				acceleration(0) = acceleration(1) = 0.;
			} else if (!xyz) {
				acceleration(2) = 0.;
			}

			const double p = now - started < 3000000ULL ? 3. * gain : gain;
			if (!(dt * p < 1.)) {
				*this = {};
				return;
			}
			if (!replay::advance(td, acceleration, dt, p)) {
				*this = {};
				return;
			}

			group = z_only ? 1 : (xyz ? 3 : 2);
		}

		void assess(const AccMidHistory &history, uint64_t now, double dt)
		{
			auto &h = health;
			const auto age = now - started;
			const double hz = 1. / dt;
			const Vec mid = history.read(delay, h.covered);
			const Vec reference = td.value + Vec{0., 0., 980.665};
			const double a = sqrt(replay::dot(mid, mid)), b = sqrt(replay::dot(reference, reference));
			const double difference = a - b;
			h.score = -1000.;
			h.mature = age > 7500000ULL;
			if (age < 3000000ULL) {
				h.minimum = h.maximum = difference;
				return;
			}
			const double alpha = .8 * dt;
			bounds(alpha, difference, h.minimum, h.maximum);
			if (!h.mature) {
				return;
			}
			const Vec error = directionError(mid, reference);
			const Vec rate = (error - h.last) * hz;
			h.last = error;
			for (int j = 0; j < 3; j++) {
				bounds(alpha, rate(j), h.low(j), h.high(j));
			}
			const double width = fabs(h.maximum - h.minimum) * .3;
			const double ratio = a > 10. && b > 10. ? divide(divide(difference, fmin(a, b)), .3) : 100.;
			h.score = 1. - (width * width + ratio * ratio);
		}
	};

	AccMidHistory history{};
	Gravity gravity{};
	Track tracks[2]{};
	PositionSelection selection{};
	uint64_t epoch{}, last{};
	bool locked{};
	// Offline initialization and MS_Status only. Never use as PX4 navigation validity.
	enum class Phase : uint16_t { inactive = 0, warming = 1, transfer = 3000, aligned = 20000, scanned = 30000, ready = 50000 };
	Phase phase{Phase::inactive};
	bool referenceReady() const { return phase == Phase::ready; }

	uint16_t transfer_count{};
	bool ins_fixed{};
	bool reference_clock{};
	uint64_t last_error{}, alignment_tick{};
	double pure{}, weight{};
	AttitudeReplay::Aid aid{};

	// Supply the first accepted IMU timestamp when replay includes alignment.
	// Zero is for standalone traces whose first tick defines the epoch.
	void reset(uint64_t imu_epoch = 0)
	{
		history.reset();
		gravity = {};
		tracks[0] = {};
		tracks[1] = {};
		selection = {};
		epoch = imu_epoch;
		last = 0;
		locked = reference_clock = false;
		phase = Phase::inactive;
		transfer_count = 0;
		ins_fixed = false;
		last_error = alignment_tick = 0;
		pure = weight = 0.;
		aid = {};
	}

	// Replay MAX from boot. Its IErrTime is zero until a primary gyro
	// error. This is not the PX4 IMU restart / clipping policy.
	void resetReference()
	{
		reset();
		reference_clock = true;
		phase = Phase::aligned;
	}

	// Local replay state, not a MAX status code. Pair with a fresh IMU.
	void resetAcquisition()
	{
		reset();
		reference_clock = true;
		phase = Phase::warming;
	}

	// MS_Attitude +24f0 precedes the warm-up heading call. On alignment
	// +872 replaces that write: update() owns the sample, not both paths.
	bool acquire(AttitudeReplay &imu, uint64_t now, const Vec &gyro_frd, const Vec &specific_frd,
		     double dt, float gain, bool eligible, const replay::Grid &grid)
	{
		if (phase != Phase::warming || now <= last || now < last_error || imu.initialized != (epoch != 0) ||
		    !imu.startDefault(gyro_frd, specific_frd, dt, gain, eligible, grid)) {
			return false;
		}
		if (!epoch) {
			epoch = now;
		}
		if (imu.pending_dt > 0.) {
			alignment_tick = now;
			phase = Phase::aligned;
		} else {
			last = now;
			history.push(now, AttitudeReplay::flu(imu.force.value));
		}
		return true;
	}

	// Only for a registered INS, at entry to the optional transfer branch.
	void resetTransfer()
	{
		resetReference();
		phase = Phase::transfer;
		transfer_count = 3000;
	}

	static bool transferValid(bool readable, uint64_t stamp, int slot, double score)
	{
		return readable && stamp && slot >= 0 && score > .6;
	}

	// MS_Attitude +53a8. Use the selected position slot and score, not
	// the INS registration index. Quaternions are in the MAX native basis.
	bool transferStep(bool readable, uint64_t stamp, int slot, double score, const replay::Q &ins,
			  const replay::Q &integral, replay::Q &correction)
	{
		if (phase != Phase::transfer) {
			return false;
		}

		if (!transferValid(readable, stamp, slot, score)) {
			// +53ba writes 3000 before the common increment at +2548.
			transfer_count = 3001;
			return false;
		}

		if (transfer_count < 4500) {
			++transfer_count;
			return false;
		}

		// Local protection: never commit a degenerate quaternion.
		if (!ins.isAllFinite() || !integral.isAllFinite() || !(ins.norm_squared() > 0.)
		    || !(integral.norm_squared() > 0.)) {
			return false;
		}

		const auto next = replay::product(ins, {integral(0), -integral(1), -integral(2), -integral(3)});
		if (!next.isAllFinite() || !(next.norm_squared() > 0.)) {
			return false;
		}

		correction = next;
		ins_fixed = true;
		phase = Phase::aligned;
		return true;
	}

	struct TransferInput {
		bool readable{};
		uint64_t stamp{};
		int slot{-1};
		double score{};
		replay::Q ins{};
	};

	// Registered INS only. Continue the existing acquisition at count 3000.
	// True means an accepted IMU tick; pending_dt distinguishes alignment.
	bool acquireTransfer(AttitudeReplay &imu, uint64_t now, const Vec &gyro_frd, const Vec &specific_frd,
			     double dt, float gain, const TransferInput &input, const replay::Grid &grid)
	{
		auto next = imu;
		return prepareTransfer(next, now, gyro_frd, specific_frd, dt, gain, grid) &&
		       finishTransfer(imu, next, now, dt, gain, input);
	}

	// MAX +4a64..538c: evaluate the candidates before the waiting
	// history write. No externally selected ID or score in this path.
	bool acquireTransferFromPvt(AttitudeReplay &imu, uint64_t now, const Vec &gyro_frd, const Vec &specific_frd,
				    double dt, float gain, bool readable, uint64_t stamp, const replay::Q &ins,
				    const Input (&inputs)[2], const replay::Grid &grid)
	{
		auto next = imu;
		if (!prepareTransfer(next, now, gyro_frd, specific_frd, dt, gain, grid)) {
			return false;
		}
		// Keep the ring in place; stage only the mutable scoring state.
		Track bank[2]{tracks[0], tracks[1]};
		auto g = gravity;
		auto choice = selection;
		const double score = assessInputs(now, dt, gain, AttitudeReplay::flu(next.force.value), inputs,
						  g, bank, choice);
		const TransferInput decision{readable, stamp, choice.selected.id, choice.selected.score, ins};
		if (!finishTransfer(imu, next, now, dt, gain, decision)) {
			return false;
		}
		gravity = g;
		pure = score;
		tracks[0] = bank[0];
		tracks[1] = bank[1];
		selection = choice;
		return true;
	}

private:
	double assessInputs(uint64_t now, double dt, double gain, const Vec &force_flu, const Input (&inputs)[2],
			    Gravity &g, Track (&bank)[2], PositionSelection &choice) const
	{
		const Vec error = AttitudeReplay::direction(force_flu, {0., 0., 1.}, -force_flu, true);
		const double score = g.update(error, sqrt(replay::dot(force_flu, force_flu)), dt, 1. / dt);
		PositionSelection::Round round(choice.selected.id, score);
		for (int j = 0; j < 2; j++) {
			const auto &r = inputs[j];
			auto &t = bank[j];
			t.advance(now, dt, gain, r.session, r.receipt, r.type, r.delay, r.velocity_enu);
			if (!t.epoch) {
				continue;
			}
			t.assess(history, now, dt);
			if (t.group && t.health.covered && t.health.mature) {
				round.offer(first + j, t.group, t.health.score);
			}
		}
		choice.update(round);
		return score;
	}

	bool prepareTransfer(AttitudeReplay &next, uint64_t now, const Vec &gyro_frd, const Vec &specific_frd,
			     double dt, float gain, const replay::Grid &grid) const
	{
		if ((phase != Phase::warming && phase != Phase::transfer) || !epoch || next.phase != 3000 ||
		    !next.initialized || now <= last || now < last_error) {
			return false;
		}

		return next.startDefault(gyro_frd, specific_frd, dt, gain, false, grid);
	}

	bool finishTransfer(AttitudeReplay &imu, AttitudeReplay &next, uint64_t now, double dt, float gain,
			    const TransferInput &input)
	{
		const bool finish = transfer_count >= 4500 && transferValid(input.readable, input.stamp, input.slot, input.score);
		if (finish) {
			// +5430 goes straight to +4b04, skipping the default derivative
			// reset. Re-enter +460 without integrating the gyro twice.
			const Vec derivative = (next.previous - imu.previous) * (1. / dt);
			if (!replay::advance(next.force, next.previous, dt, gain) ||
			    !replay::advance(next.change, derivative, dt, gain)) {
				return false;
			}
		}

		if (phase == Phase::warming) {
			phase = Phase::transfer;
			transfer_count = 3000;
		}
		const auto &q = next.integral;
		if (transferStep(input.readable, input.stamp, input.slot, input.score, input.ins,
				 {q(0), q(1), -q(2), -q(3)}, next.joint)) {
			alignment_tick = now;
			next.phase = 20000;
			next.pending_dt = dt;
		} else if (finish) {
			return false; // Degenerate quaternion: retry without consuming this tick.
		} else {
			last = now;
			history.push(now, AttitudeReplay::flu(next.force.value));
		}
		imu = next;
		return true;
	}

public:
	// Dispatch in time order before the corresponding attitude tick.
	bool gyroReport(uint64_t time_us, unsigned index, bool data_error)
	{
		if (!reference_clock || !time_us || time_us < last || time_us < last_error) {
			return false;
		}

		if (index == 0 && data_error) {
			locked = false;
			last_error = time_us;
		}

		return true;
	}

	// Positive scores arm the latch only after five seconds. Once latched,
	// loss of a positive score blocks correction instead of restoring half gain.
	double gate(double score, uint64_t elapsed)
	{
		if (score > 0.) {
			locked = locked || elapsed > 5000000ULL;
			return score;
		}
		return locked ? 0. : .5;
	}

	// Call once per accepted IMU prediction. Input receipt zero means absent.
	// Publish neither a slot nor delayed data when the ring cannot cover it.
	bool update(uint64_t now, double dt, double gain, const Vec &force_flu, const Input (&inputs)[2])
	{
		if (phase == Phase::warming || phase == Phase::transfer || (alignment_tick && now != alignment_tick) ||
		    !now || now < epoch || now < last_error || now <= last ||
		    !std::isfinite(dt) || !std::isfinite(gain) ||
		    !(dt > 0. && gain > 0. && dt * gain < 1.) || !force_flu.isAllFinite()) {
			return false;
		}
		if (!epoch) {
			epoch = now;
		}
		alignment_tick = 0;
		last = now;
		history.push(now, force_flu);
		pure = assessInputs(now, dt, gain, force_flu, inputs, gravity, tracks, selection);
		// MS_Attitude +44c tests IErr before heading (+2cc4) and the
		// current score gate (+3054). Even an empty scan finishes at
		// Heading +3198. A later gyro error clears IErr, not Ready.
		if (phase == Phase::scanned && locked) {
			phase = Phase::ready;

		} else if (phase == Phase::aligned) {
			phase = Phase::scanned;
		}

		weight = gate(selection.selected.score, now - (reference_clock ? last_error : epoch));
		aid = {};
		if (selection.selected.id >= 0) {
			const auto &t = tracks[selection.selected.id - first];
			bool covered = false;
			aid.delayed_flu = history.read(t.delay, covered);
			if (!covered) {
				return false;
			}
			aid.acceleration_enu = t.td.value;
		}
		return true;
	}
};
} // namespace kty
