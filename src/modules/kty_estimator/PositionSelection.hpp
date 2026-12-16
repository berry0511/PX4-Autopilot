#pragma once

#include <cmath>

namespace kty
{
// MAX's current_pos_sensor is distinct from the heading sensor selection.
// Group 0 denotes pure acceleration, 1 Z, 2 XY, 3 XYZ.
struct PositionSelection {
	struct Candidate {
		int id{-1};
		int group{};
		double score{-1000.};
	};

	struct Round {
		double pure_score;
		Candidate prior{};
		Candidate best[4]{};

		Round(int current, double pure) : pure_score(pure)
		{
			prior = current < 0 ? Candidate{-1, 0, pure} : Candidate{current, 0, -10000.};

			for (auto &entry : best) {
				entry.score = -1.e11;
			}
		}

		// Submit in ascending sensor index order. Ties retain the first winner.
		void offer(int id, int group, double score)
		{
			if (id < 0 || group < 1 || group > 3 || !std::isfinite(score)) {
				return;
			}

			const Candidate next{id, group, score};

			if (id == prior.id) {
				prior = next;
			}

			if (score > best[group].score) {
				best[group] = next;
			}
		}
	};

	Candidate selected{};

	void update(const Round &round)
	{
		for (int g = 3; g > 0; --g) {
			if (round.best[g].score > 0. && (round.prior.score <= 0. || round.prior.group < g)) {
				selected = round.best[g];
				return;
			}
		}

		if (round.prior.score >= 0.) {
			selected = round.prior;
			return;
		}

		// A retained ID alone does not imply a usable correction.
		for (int g = 3; g > 0; --g) {
			if (round.best[g].id >= 0) {
				selected = round.best[g];
				return;
			}
		}

		selected = {-1, 0, round.pure_score};
	}
};
}
