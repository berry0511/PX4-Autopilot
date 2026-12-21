#pragma once

#include "TiltCorrection.hpp"

namespace kty
{
// Single pre-update snapshot. Only the opt-in ground diagnostic accumulates it.
struct AidedTilt {
	matrix::Vector3d residual_enu{}, step_enu{}, bias_frd{};

	void compute(const matrix::Quatd &correction, const matrix::Quatd &absolute, const matrix::Quatd &integral,
		     const matrix::Vector3d &mid_flu, const matrix::Vector3d &position_enu, const matrix::Vector3d &gyro_frd,
		     double acc_limit, double gyro_limit, double p, double i, double weight, double dt)
	{
		// E = NED to ENU, F = FRD to FLU. In H*C*Q the intermediate bases cancel.
		constexpr double s = 0.7071067811865475244;
		const matrix::Quatd earth{0., s, s, 0.};
		const matrix::Quatd body{0., 1., 0., 0.};
		const auto c = earth * correction * body.inversed();
		const auto h = earth * absolute * earth.inversed();
		residual_enu = aidedError(c, h, mid_flu, position_enu);
		matrix::Vector3d bias_input{};
		aidedSteps(residual_enu, acc_limit, gyro_limit, p, weight, dt, step_enu, bias_input);
		// Transform the earth increment back to NED; use the original FRD rate at the strict cutoff.
		const matrix::Vector3d ned{bias_input(1), bias_input(0), -bias_input(2)};
		bias_frd = biasStep(correction, integral, ned, gyro_frd, i, false);
	}
};
} // namespace kty
