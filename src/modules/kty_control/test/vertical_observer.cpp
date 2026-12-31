#include "../VerticalObserver.hpp"
#include <cassert>
#include <initializer_list>

static void reconnect(unsigned hz, unsigned gap, double target)
{
	kty::VerticalObserver observer;
	kty::VerticalObserver::Estimate out;
	constexpr double lag = .04f;
	assert(observer.reset(hz, 30., lag));

	for (unsigned i = 0; i < gap; ++i) {
		assert(observer.correct(200., out, false));
		assert(observer.feedback(90., .8, false));
		assert(!observer.driveKnown() && observer.predictedDrive() == 30.);
	}

	assert(observer.correct(200., out));
	assert(fabs(out.hover - 30.) < 1.e-9 && fabs(out.force - 980.665) < 1.e-9);
	assert(observer.feedback(target, 1.));
	const double weight = fmin(1., fmax(1., gap) / (hz * lag));
	const double first = 30. + weight * (target - 30.);
	assert(observer.driveKnown() && fabs(observer.predictedDrive() - first) < 1.e-9);
	assert(observer.correct(0., out));
	assert(fabs(out.force - first * out.gain) < 1.e-9);
	assert(observer.feedback(target, 1.));
	assert(fabs(observer.predictedDrive() - first - (target - first) / (hz * lag)) < 1.e-9);
}

int main()
{
	for (unsigned hz : {250u, 800u}) {
		reconnect(hz, 0, 60.);
		reconnect(hz, 1, 60.);
		reconnect(hz, 3, 0.);
		reconnect(hz, hz / 25 - 1, 60.);
		reconnect(hz, hz / 25, 60.);
		reconnect(hz, hz / 25 + 1, 60.);
		reconnect(hz, hz, 100.);

		kty::VerticalObserver drive;
		kty::VerticalObserver::Estimate estimate;
		assert(drive.reset(hz, 30., .04));
		assert(drive.correct(0., estimate));
		assert(drive.feedback(0., 1., true, true));
		assert(fabs(drive.predictedDrive() - 30. * (1. - 1. / (hz * .04))) < 1.e-9);
		assert(drive.correct(0., estimate, false));
		assert(drive.feedback(0., 1., false));
		assert(drive.correct(0., estimate));
		assert(drive.feedback(0., 1., true, true));
		assert(drive.driveKnown() && drive.predictedDrive() == 0.);
		assert(drive.correct(0., estimate) && estimate.force == 0.);
		assert(drive.feedback(30., 1.));
		assert(fabs(drive.predictedDrive() - 30. / (hz * .04)) < 1.e-9);
	}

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
