#include "../PositionHealth.hpp"
#include <cassert>

int main()
{
	kty::AccMidHistory h{};
	bool covered{};
	h.push({1., 0., 0.});
	assert(h.read(.004, 250., covered).norm() < 1.e-12 && !covered);

	for (int i = 2; i <= 3001; ++i) {
		h.push({double(i), 0., 0.});
	}

	assert(h.read(0., 250., covered)(0) > 3000.5 && covered);
	assert(std::fabs(h.read(1499., 1., covered)(0) - 1502.) < 1.e-12 && covered);
	assert(std::fabs(h.read(1500., 1., covered)(0) - 1502.) < 1.e-12 && !covered);
	h.reset();
	assert(h.read(0., 250., covered).norm() < 1.e-12 && !covered);
	h.push({0., 0., 980.665});
	kty::PositionHealth s{};
	s.update(h, 0., {}, 2999999, .004);
	assert(s.covered && !s.mature && s.score < -999.);
	s.update(h, 0., {}, 7500000, .004);
	assert(!s.mature && s.score < -999.);
	s.update(h, 0., {}, 7500001, .004);
	assert(s.mature && std::fabs(s.score - 1.) < 1.e-12);
	s.update(h, 0., {0., 0., -980.665}, 7504001, .004);
	assert(s.score < -9999.);
}
