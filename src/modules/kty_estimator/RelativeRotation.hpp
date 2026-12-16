#pragma once

#include <cmath>

namespace kty
{
// Gyro-only relative rotation. No alignment, bias learning or navigation validity.
class RelativeRotation
{
public:
	void reset()
	{
		_q[0] = 1.f;
		_q[1] = _q[2] = _q[3] = 0.f;
	}

	bool step(const float delta[3], float result[4])
	{
		const float a = .5f * delta[0];
		const float b = .5f * delta[1];
		const float c = .5f * delta[2];
		const float w = _q[0], x = _q[1], y = _q[2], z = _q[3];
		const float next[4] = {
			w - x * a - y * b - z * c,
			x + w * a + y * c - z * b,
			y + w * b + z * a - x * c,
			z + w * c + x * b - y * a
		};
		float norm2 = 0.f;

		for (float component : next) {
			norm2 += component * component;
		}

		if (!std::isfinite(norm2) || norm2 <= 0.f) {
			reset();
			return false;
		}

		const float scale = 1.f / sqrtf(norm2);

		for (int i = 0; i < 4; ++i) {
			result[i] = _q[i] = next[i] * scale;
		}

		return true;
	}

private:
	float _q[4]{1.f, 0.f, 0.f, 0.f};
};
}
