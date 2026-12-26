#include "../ImuHandover.hpp"
#include "../../kty_control/ObserverClock.hpp"
#include <uORB/topics/kty_control_history.h>
#include <cassert>
#include <cstdio>

using Pair = kty::ImuHandover;
constexpr uint32_t dt = Pair::period;

static kty_imu_s packet(unsigned index, bool backup, int skew)
{
	kty_imu_s p{};
	auto &m = p.imu;
	m.gyro_device_id = backup ? 21 : 11;
	m.accel_device_id = backup ? 20 : 10;
	m.gyro_calibration_count = backup ? 2 : 1;
	m.timestamp_sample = 1000000 + index * dt + skew;
	p.accel_end = m.timestamp_sample - (backup ? dt / 4 : dt / 3);
	p.timestamp = m.timestamp = m.timestamp_sample + dt / 8;
	m.delta_angle_dt = m.delta_velocity_dt = dt;
	m.delta_angle[0] = .2f * dt * 1.e-6f;
	m.delta_velocity[2] = -9.81f * dt * 1.e-6f;
	p.sequence = index;
	return p;
}

static bool accept(kty::ObserverClock &clock, const kty_imu_s &p)
{
	kty_control_history_s h{};
	h.timestamp = p.timestamp;
	h.epoch = 1000000;
	h.imu = p.imu;
	h.accel_end = p.accel_end;
	return clock.accept(h, h.timestamp);
}

int main()
{
	constexpr unsigned count = kty::Timing::observer_hz / 4;
	const auto primary = packet(count, false, 0);
	auto replay = primary;
	assert(Pair::duplicate(replay, primary.imu, primary.accel_end));
	replay.imu.delta_angle[2] = NAN;
	assert(!Pair::duplicate(replay, primary.imu, primary.accel_end));
	replay = primary;
	replay.data_gap = true;
	assert(!Pair::duplicate(replay, primary.imu, primary.accel_end));
	replay = primary;
	replay.imu.accel_calibration_count++;
	assert(!Pair::duplicate(replay, primary.imu, primary.accel_end));

	for (int phase = -4; phase <= 4; ++phase) {
		for (int fault = 0; fault <= 11; ++fault) {
			const int skew = phase * int(dt) / 10;
			Pair pair{};
			kty_imu_s out{};
			for (unsigned i = 1; i <= count; ++i) {
				const auto p = packet(i, false, 0);
				const auto b = packet(i, true, skew);
				pair.observe(b, p.imu, p.accel_end, p.timestamp > b.timestamp ? p.timestamp : b.timestamp);
				if (i < count / 4) { assert(!pair.take(p.imu, p.accel_end, b.timestamp, out)); }
			}
			auto b = packet(count + 1, true, skew);
			switch (fault) {
			case 1: b.data_gap = true; break;
			case 2: ++b.sequence; break;
			case 3: ++b.accel_end; break;
			case 4: ++b.imu.timestamp_sample; break;
			case 5: b.imu.gyro_device_id = 11; break;
			case 6: b.imu.delta_angle_clipping = 1; break;
			case 7: b.imu.delta_velocity_clipping = 1; break;
			case 8: b.imu.delta_angle[1] = NAN; break;
			case 9: ++b.imu.accel_calibration_count; break;
			case 10: b.imu.delta_velocity[1] = .002f * dt; break;
			case 11: b.imu.delta_angle[0] = .001f * dt; break;
			}
			pair.observe(b, primary.imu, primary.accel_end, b.timestamp);
			const auto next = packet(count + 2, true, skew);
			pair.observe(next, primary.imu, primary.accel_end, next.timestamp);
			const bool ok = pair.take(primary.imu, primary.accel_end, next.timestamp, out);
			assert(ok == (fault == 0));
			if (!ok) { continue; }

			assert(Pair::connected(out, primary.imu, primary.accel_end));
			assert(fabsf(out.imu.delta_angle[0] - .2e-6f * out.imu.delta_angle_dt) < 1.e-8f);
			assert(fabsf(out.imu.delta_velocity[2] + 9.81e-6f * out.imu.delta_velocity_dt) < 1.e-7f);
			kty::ObserverClock clock;
			assert(accept(clock, primary) && accept(clock, out) && accept(clock, packet(count + 3, true, skew)));
			assert(!pair.take(primary.imu, primary.accel_end, next.timestamp + 3 * dt, out));
			assert(!pair.take(primary.imu, primary.accel_end, next.timestamp - dt, out));
			pair.finishHandover();
			assert(pair.replayed(next, out.imu, out.accel_end));
			assert(!pair.replayed(out, out.imu, out.accel_end));
			auto conflict = next;
			conflict.imu.delta_angle[0] += .01f;
			assert(!pair.replayed(conflict, out.imu, out.accel_end));
			conflict = next;
			conflict.data_gap = true;
			assert(!pair.replayed(conflict, out.imu, out.accel_end));
		}
	}
	printf("PASS IMU %u Hz: 9 phases, nominal and 11 rejected faults, output clock continuity\n",
	       kty::Timing::observer_hz);
}
