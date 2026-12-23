#pragma once

namespace kty
{
// A non-negative reference nonlinearity requires f >= 1 - m.
// In particular, a legacy linear inverse must use the full interval.
constexpr bool validMotorCurve(float factor, float full)
{
	return full >= .6f && full <= 1.f && factor >= 0.f && factor <= 1.f && factor + full >= 1.f;
}
}
