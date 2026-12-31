// Offline PX4 pseudo-inverse and KTY request-envelope regression. No publishers.
#include "../NativeAllocation.hpp"
#include <cassert>
#include <cstdio>
#include <initializer_list>

using Native = kty::NativeAllocation;
using Vector = ControlAllocation::ActuatorVector;

struct Projection : ControlAllocationPseudoInverse {
	using ControlAllocationPseudoInverse::updatePseudoInverse;
	using ControlAllocationPseudoInverse::_mix;
};

static void examples()
{
	Vector lo{}, hi{}, trim{};
	hi.setAll(1.f);

	for (float offset : {0.f, .25f, .4f, .6f}) {
		Projection p;
		matrix::Matrix<float, 6, 16> e{};

		for (int i = 0; i < 4; ++i) {
			e(0, i) = -(i == 0 || i == 3 ? 1.f : -1.f) + offset;
			e(1, i) = (i == 0 || i == 2 ? 1.f : -1.f) - offset;
			e(2, i) = i < 2 ? 1.f : -1.f;
			e(5, i) = -1.f;
		}

		p.setActuatorMax(hi);
		p.setActuatorMin(lo);
		p.setNormalizeRPY(true);
		p.setEffectivenessMatrix(e, trim, {}, 4, true);
		p.updatePseudoInverse();

		for (float hover : {.25f, .5f, .6f, .8f}) {
			matrix::Vector<float, 6> target{};
			target(5) = -hover;
			p.setControlSetpoint(target);
			p.allocate();
			const auto motors = p.getActuatorSetpoint();
			bool inside = true;

			for (int i = 0; i < 4; ++i) { inside &= motors(i) > 0.f && motors(i) < 1.f; }

			const float margin = Native::trimMargin(p._mix, 4, trim, lo, hi, hover);
			assert((margin > 0.f) == inside);

			if (inside) {
				assert((matrix::Vector<float, 6>(p.getAllocatedControl() - target).norm() < 1.e-4f));

				for (int axis : {0, 1, 2, 5}) {
					for (float sign : {-1.f, 1.f}) {
						auto step = target;
						step(axis) += sign * margin * .5f;
						p.setControlSetpoint(step);
						p.allocate();
						const auto x = p.getActuatorSetpoint();

						for (int i = 0; i < 4; ++i) { assert(x(i) >= 0.f && x(i) <= 1.f); }

						assert((matrix::Vector<float, 6>(p.getAllocatedControl() - step).norm() < 1.e-4f));
					}
				}
			}

			printf("offset %.2f hover %.2f normalized margin %.6f\n", double(offset), double(hover), double(margin));
		}

		if (offset <= .4f) {
			for (float c : {0.f, .1f, .5f, .9f}) {
				for (float r : {.009567f, .4f, -1.f}) {
					for (float turn : {-.3f, 0.f, .3f}) {
						const auto b = Native::envelope(p._mix, 4, trim, lo, hi, r, .023097f, turn, c, 50., -1);
						assert(b.collective >= 0.f && b.collective <= c);
						assert(b.roll_pitch >= 0.f && b.roll_pitch <= 1.f);
						assert(b.yaw_scale >= 0.f && b.yaw_scale <= 1.f);

						for (int i = 0; i < 4; ++i) {
							const float base = -p._mix(i, 5) * b.collective + b.roll_pitch *
									   (p._mix(i, 0) * r + p._mix(i, 1) * .023097f);
							const float full = base + p._mix(i, 2) * b.yaw_scale * turn;
							assert(full >= -1.e-6f && full <= 1.000001f);
						}
					}
				}
			}
		}

		if (offset == .25f) {
			for (int mode : {0, 1, 2}) {
				const float angle = mode == 2 ? M_PI_F / 4 : M_PI_F / 8;
				const auto edge = Native::envelope(p._mix, 4, trim, lo, hi, .9f * cosf(angle), .9f * sinf(angle),
								  -.3f, .6f, 50., mode);
				printf("close bounds mode=%d rp=%.8f yaw=%.8f c=%.8f\n", mode, double(edge.roll_pitch),
				       double(edge.yaw_scale), double(edge.collective));
				assert(edge.yaw_scale > (mode == 2 ? .33f : .49f));
			}
		}

		if (offset == 0.f) {
			const auto clip = Native::envelope(p._mix, 4, trim, lo, hi, .1f, .1f, -.101f, .1f, 50., -1);
			printf("clip rp=%.8f yaw=%.8f c=%.8f\n", double(clip.roll_pitch), double(clip.yaw_scale), double(clip.collective));
			assert(clip.roll_pitch == 1.f && fabsf(clip.yaw_scale * .101f - .1f) < 1.e-6f && clip.collective == .1f);

			const auto pending = Native::envelope(p._mix, 4, trim, lo, hi, .1f, .1f, -.05f, .1f, 50., -2);
			assert(pending.roll_pitch < 1.f);

			for (int mode : {-1, 2}) {
				const auto joint = Native::envelope(p._mix, 4, trim, lo, hi, .1f, .1f, -.05f, .1f, 50., mode);
				assert(joint.roll_pitch == 1.f && joint.yaw_scale == 1.f && joint.collective == .1f);
			}

			for (int mode : {0, 1}) {
				const auto high = Native::envelope(p._mix, 4, trim, lo, hi, 0.f, 0.f, -.3f, .9f, 50., mode);
				assert(fabsf(high.yaw_scale * .3f - .25f) < 1.e-6f);
			}

			const auto full = Native::envelope(p._mix, 4, trim, lo, hi, 0.f, 0.f, -.3f, .1f, 50., 2);
			assert(full.yaw_scale == 1.f && full.collective == .1f);
			assert(full.published(10.) == 10.);

			// Symmetric 4X at low thrust: 85% hover budget, no amplification.
			const float s = Native::envelope(p._mix, 4, trim, lo, hi, 1.f, 0.f, 0.f, .1f, 40., 1).roll_pitch;
			assert(fabsf(s - .34f * sqrtf(2.f)) < 1.e-5f);
			assert(Native::envelope(p._mix, 4, trim, lo, hi, .1f, 0.f, 0.f, .1f, 40., 1).roll_pitch == 1.f);
		}
	}
}

static void directions()
{
	Native::Mix mix{};
	Vector lo{}, hi{}, trim{};
	hi.setAll(1.f);

	for (int i = 0; i < 6; ++i) {
		mix(i, 0) = i % 2 ? -1.f : 1.f;
		mix(i, 1) = i < 3 ? 1.f : -1.f;
		mix(i, 2) = i % 3 ? -1.f : 1.f;
		mix(i, 5) = i == 0 ? .2f : (i == 1 ? 0.f : -1.f);
	}

	// Mixed signs alone do not decide feasibility. Explicit nonzero trim
	// and reversible ranges are synthetic tests, not an applied layout.
	assert(Native::trimMargin(mix, 6, trim, lo, hi, .4f) == 0.f);
	trim(0) = trim(1) = .25f;
	assert(Native::trimMargin(mix, 6, trim, lo, hi, .4f) > 0.f);
	trim(0) = trim(1) = 0.f;
	lo(0) = lo(1) = -1.f;
	assert(Native::trimMargin(mix, 6, trim, lo, hi, .4f) > 0.f);
	hi(5) = .4f;
	assert(Native::trimMargin(mix, 6, trim, lo, hi, .4f) == 0.f);

	for (int sign : {-1, 1}) {
		const float scale = Native::envelope(mix, 6, trim, lo, hi, sign * .5f, .2f, 0.f, .3f, 40., 1).roll_pitch;
		assert(scale >= 0.f && scale <= 1.f);
	}

	puts("PASS signed and zero collective coefficients, redundant bounds, saturation");
}

int main()
{
	examples();
	directions();
}
