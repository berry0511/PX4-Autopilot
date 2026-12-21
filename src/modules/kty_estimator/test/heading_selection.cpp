// Standalone deterministic regression; build with assertions enabled.
#include "../HeadingSelection.hpp"
#include <cassert>

int main()
{
	using Heading = kty::HeadingSelection;
	Heading h{};
	Heading::Source s[Heading::count]{};
	const auto tick = [&]() { return h.update(s, .004); };

	assert(tick() == 0. && h.selected == -1);
	s[1] = {.4, 1.};
	assert(tick() == 0. && h.selected == -1);
	s[1] = s[2] = {.5, M_PI - .01};
	assert(tick() == 0. && h.selected == 1);
	s[1].angle = -M_PI + .01;
	s[0] = {.99, 0.};
	assert(std::fabs(tick() - .00006) < 1.e-14 && h.selected == 1);

	s[3] = {.01, -1.};
	s[4] = {.9, 2.};
	assert(tick() == 0. && h.selected == 3 && h.offset == -1.);
	s[3].score = 0.;
	assert(tick() == 0. && h.selected == 3);
	s[3].score = -.01;
	assert(tick() == 0. && h.selected == 4 && h.offset == 2.);
	s[4].score = 0.;
	assert(tick() == 0. && h.selected == 4);
	s[4] = {};
	assert(tick() == 0. && h.selected == 0);
	s[0].angle = NAN;
	assert(tick() == 0. && h.selected == 1);
	s[0] = s[1] = s[2] = {};
	assert(tick() == 0. && h.selected == -1);
}
