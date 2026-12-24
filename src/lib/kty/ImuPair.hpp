#pragma once

#include <uORB/topics/sensor_accel.h>
#include <uORB/topics/sensor_gyro.h>

namespace kty
{
// One outstanding half per uORB subscription. Do not consume a younger
// sample from a stream until the opposite stream has caught up.
struct ImuPair {
	enum class Result { Wait, Dropped, Anchor, Ready };
	sensor_accel_s accel{};
	sensor_gyro_s gyro{};

	template<class AccelSub, class GyroSub>
	Result next(AccelSub &a, GyroSub &g)
	{
		if (!_have_accel) { _have_accel = a.update(&accel); }
		if (!_have_gyro) { _have_gyro = g.update(&gyro); }

		if (!_have_accel || !_have_gyro) { return Result::Wait; }

		const auto at = accel.timestamp_sample;
		const auto gt = gyro.timestamp_sample;
		_have_accel = at > gt;
		_have_gyro = gt > at;

		if (at != gt || !at || at <= _last) {
			_gap = true;
			return Result::Dropped;
		}

		const bool anchor = !_last || _gap;
		_last = at;
		_gap = false;
		return anchor ? Result::Anchor : Result::Ready;
	}

private:
	uint64_t _last{};
	bool _have_accel{}, _have_gyro{}, _gap{};
};
}
