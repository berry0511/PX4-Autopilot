#include "../RateObserver.hpp"
#include <cassert>

int main()
{
	using Observer = kty::RateObserver;
	Observer obs;
	Observer::Estimate out;
	assert(!obs.correct(0., false, out));
	assert(obs.reset(Observer::Profile::yaw(800.)));
	assert(obs.correct(0., false, out) && out.power == 0.);
	assert(obs.feedback(4., .5));
	assert(obs.correct(0., false, out) && out.power == 2. && out.rate == 0.);
	assert(obs.feedback(0., 1.));
	assert(obs.correct(0., false, out) && out.power == 0. && out.rate > 0.);
	assert(!obs.correct(0., true, out) && out.rate == 0.);
	assert(!obs.feedback(0., 1.));
	assert(obs.reset({}) && obs.correct(0., false, out));
	assert(obs.feedback(4., .5));
	assert(obs.correct(0., false, out) && fabs(out.power - 11. / (kty::Timing::observer_hz * double(.07f))) < 1.e-12);
	assert(!obs.feedback(0., 0.));
	assert(!obs.correct(0., false, out));
	assert(obs.reset({}) && !obs.correct(NAN, false, out));
	assert(obs.reset({}) && obs.correct(0., true, out) && !obs.feedback(INFINITY, 1.));
	Observer::Profile p{};
	p.center[0] = 390.;
	p.width[0] = 12.;
	assert(!obs.reset(p));
	assert(!obs.correct(0., true, out));
	p.center[0] = 60.;
	assert(obs.reset(p));

	for (int i = 0; i < 1600; ++i) {
		assert(obs.correct(sin(.05 * i), i >= 800, out));
		assert(i >= 800 || out.derivative == 0.);
		assert(obs.feedback(0., 1.));
	}
}
