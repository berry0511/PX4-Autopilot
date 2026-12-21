#pragma once

#include <cmath>

namespace kty
{
// MAX tracking phase only: slots 0..2 magnetic, 3..4 dual antenna.
// PX4 sensor_selection identifies IMUs; it does not arbitrate these scores.
struct HeadingSelection {
	struct Source {
		double score{-1000.};
		double angle{}; // signed residual in radians, expressed in a common correction convention
	};

	static constexpr int first_dao = 3;
	static constexpr int count = 5;
	int selected{-1};
	double offset{};

	double update(const Source (&sources)[count], double dt)
	{
		if (!(dt > 0.) || !std::isfinite(dt)) {
			selected = -1;
			return 0.;
		}

		const auto usable = [&](int i) {
			return std::isfinite(sources[i].score) && std::isfinite(sources[i].angle)
			       && std::fabs(sources[i].angle) <= M_PI;
		};

		int next = -1;

		for (int i = first_dao; i < count; ++i) {
			if (usable(i) && sources[i].score > 0.) {
				next = i; // First positive DAO, not the largest score.
				break;
			}
		}

		const bool keep = selected >= 0 && selected < count && usable(selected) && sources[selected].score >= 0.;

		if (next >= 0) {
			if (keep && selected >= first_dao) {
				next = selected;
			}

		} else {
			double best = 0.;

			for (int i = 0; i < first_dao; ++i) {
				if (usable(i) && sources[i].score > best) {
					best = sources[i].score;
					next = i;
				}
			}

			// With a positive magnetic candidate MAX can even retain a zero-score DAO.
			if (best > 0. && keep) {
				next = selected;

			} else if (best <= 0.4) {
				next = -1;
			}
		}

		if (next != selected && next >= 0) {
			offset = sources[next].angle;
		}

		selected = next;

		if (selected < 0) {
			return 0.;
		}

		const Source &source = sources[selected];
		double error = source.angle - offset;

		if (error > M_PI) {
			error -= 2. * M_PI;

		} else if (error < -M_PI) {
			error += 2. * M_PI;
		}

		return error * (1.5 * dt * source.score);
	}
};
}
