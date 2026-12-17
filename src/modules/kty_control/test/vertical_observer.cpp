#include "../VerticalObserver.hpp"
#include <cassert>

int main()
{
	kty::VerticalObserver observer;
	kty::VerticalObserver::Estimate out;
	assert(!observer.correct(0., out));
	assert(!observer.reset(10.));
	assert(observer.reset(800., 30.));

	for (int i = 0; i < 800; ++i) {
		assert(observer.correct(0., out));
		assert(fabs(out.hover - 30.) < 1.e-9 && fabs(out.acceleration) < 1.e-9);
		assert(observer.feedback(30., 1.));
	}

	assert(!observer.feedback(30., 1.));
	assert(!observer.correct(0., out));
	assert(observer.reset(800.));
	assert(observer.correct(0., out) && out.gain == 10.);
	assert(!observer.correct(0., out) && out.gain == 0.);
	assert(observer.reset(800., 30.));
	assert(observer.correct(0., out));
	assert(!observer.feedback(40., 0.));
	assert(!observer.correct(0., out));
	assert(observer.reset(800.) && !observer.correct(NAN, out));
	assert(observer.reset(800., .2) && observer.correct(0., out) && out.gain == 1000.);
	return 0;
}
