#pragma once

#include "GlobalSelection.hpp"
#include <cstdint>

namespace kty
{
// MS_Position +0x475c..0x50f6. Filter state inputs, not raw sensor samples.
struct GlobalStability {
	struct Range {
		double hi{}, lo{};

		void update(double value, double alpha)
		{
			hi = value > hi ? value : hi + alpha * (value - hi);
			lo = value < lo ? value : lo + alpha * (value - lo);
		}

		double width() const { return hi - lo; }
	};

	struct Axis {
		Range range[3]{};
		double health{}, offset{};
		uint64_t time{};
		bool present{}, stable{};

		void update(double dt, uint64_t now, bool enabled, bool wide, bool vertical,
			    double pos8, double pos16, double vel8, double vel16)
		{
			if (!enabled) {
				present = stable = false;
				return; // Position_Infs survives destruction of Stabilization_Chks.
			}

			if (!present) {
				present = true;
				health = 200.;
				range[0] = {pos8 + 100., pos8 - 100.};
				range[1] = range[2] = {100., -100.};
			}

			range[0].update(pos8, 3. * dt);
			range[1].update(vertical ? pos16 : vel8, 3. * dt);
			range[2].update(vel16, 3. * dt);
			const double spread = range[1].width();
			const double target = (fabs(vel8) * 3.5) * .1 + (spread * 5.) * .1;
			health += (.07 * dt) * fmax(-350., fmin(350., target - health));

			// XY uses literal-pool doubles; Z uses exact VFP immediates.
			const double exit_width = vertical ? (wide ? 27. : 9.) :
						  (wide ? 26.999999284744263 : 8.999999761581421);
			// Z tests position-rate spread in both branches (+0x500c, +0x5074).
			const double width = (vertical || wide) ? spread : range[0].width();

			if (width < (wide ? 15. : 5.)) {
				stable = true;

			} else if (width > exit_width) {
				stable = false;
			}

			if (stable) {
				offset = .5 * (range[0].hi + range[0].lo);
				time = now;
			}
		}
	};

	Axis axis[3]{};

	// Copy numeric fields only. Availability, trust and map have independent producers.
	void copyTo(GlobalSelection::Slot &slot) const
	{
		for (int i = 0; i < 3; ++i) {
			slot.lt_health(i) = axis[i].health;
			slot.offset(i) = axis[i].offset;
		}
	}
};
}
