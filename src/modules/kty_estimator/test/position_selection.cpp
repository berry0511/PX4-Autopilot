#include "../PositionSelection.hpp"
#include <cassert>

int main()
{
	kty::PositionSelection s{};
	auto step = [&](double pure, int a, double x, int b, double y) {
		kty::PositionSelection::Round r(s.selected.id, pure);
		r.offer(6, a, x);
		r.offer(7, b, y);
		s.update(r);
		return s.selected.id;
	};
	assert(step(.9, 0, -1000., 0, -1000.) == -1);
	assert(step(.9, 2, .8, 2, .8) == 6);
	assert(step(.9, 2, .4, 2, .99) == 6);
	assert(step(.9, 2, .4, 3, .1) == 7);
	assert(step(.9, 2, -.1, 3, 0.) == 7);
	assert(step(.9, 2, .1, 3, 0.) == 6);
	assert(step(.9, 2, -.1, 3, -.5) == 7);
	assert(s.selected.score < 0.);
	assert(step(.9, 0, -1000., -1, 0.) == -1);
	assert(s.selected.score > .89);
	assert(step(-1., 2, NAN, 0, 1.) == -1);
}
