#pragma once

#include "InertialPrediction.hpp"
#include "TrackingDifferentiator.hpp"
#include <lib/ringbuffer/TimestampedRingBuffer.hpp>

namespace kty
{
// MS_Position 0x4030–4110, 0x65fc–6688: read before each tenth write.
struct NavigationErrors {
	struct Sample {
		uint64_t time_us{};
		matrix::Vector3d position{}, velocity{};
	};

	struct Channel {
		TrackingDifferentiator position{}, velocity{};
		matrix::Vector3d previous{};
		uint64_t epoch{}, history_time{};
		int group{};

		void observe(uint64_t session, int dimensions, const Sample *past, const matrix::Vector3d &measurement,
			     double dt)
		{
			if (!session || !past || (dimensions != 2 && dimensions != 3) || !measurement.isAllFinite()) {
				*this = {};
				return;
			}

			auto error = measurement - past->position;

			if (dimensions == 2) {
				error(2) = 0.;
			}

			if (epoch != session || group != dimensions) {
				*this = {};
				epoch = session;
				group = dimensions;
				position.value = previous = error;
			}

			// MS_Main.cpp slots 8–11 all default to 7. Difference at IMU rate, not PVT rate.
			if (!position.update(error, dt, 7.) || !velocity.update((error - previous) * (1. / dt), dt, 7.)) {
				*this = {};
				return;
			}

			previous = error;
			history_time = past->time_us;
		}
	};

	static constexpr unsigned capacity = 120;
	TimestampedRingBuffer<Sample, capacity> history;
	Channel channels[2]{};
	unsigned phase{};
	int active{};

	void reset()
	{
		history.reset();
		phase = 0;
		active = 0;
		channels[0] = {};
		channels[1] = {};
	}

	const Sample *lookup(double delay, double frequency)
	{
		const double steps = delay * frequency / 10.;

		if (!(delay >= 0. && frequency > 0. && steps < capacity)) {
			return nullptr;
		}

		const unsigned lag = static_cast<unsigned>(steps) + (phase < 5 ? 1u : 0u);

		if (lag >= capacity) {
			return nullptr;
		}

		auto &entry = history[(history.get_newest_index() + capacity - lag) % capacity];
		return entry.time_us ? &entry : nullptr;
	}

	void store(uint64_t now, const InertialPrediction &state)
	{
		if (++phase == 10) {
			phase = 0;
			history.push({now, state.position, state.velocity});
		}
	}
};
}
