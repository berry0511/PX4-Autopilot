#include "../PositionReplay.hpp"
#include "../AttitudeReplay.hpp"
#include "../HeadingReplay.hpp"
#include "../../kty_estimator/NavigationCycle.hpp"
#include "../../kty_estimator/VerticalSelection.hpp"
#include "../../kty_estimator/HorizontalSelection.hpp"
#include "../../kty_estimator/HorizontalFeedback.hpp"
#include "../../kty_estimator/VerticalFeedback.hpp"
#include "../../kty_estimator/GlobalPvtGate.hpp"
#include <initializer_list>
#include "../HomeReference.hpp"
#include "GlobalTarget.hpp"
#include <cassert>

int main()
{
	using namespace kty;
	{
		PositionReplay::Track track{};
		GyroHistory ring{};
		static replay::Grid grid{};
		grid[128] = 1.;
		grid[384] = -1.;
		const auto packet = [&](int frame, uint64_t stamp) {
			return track.resolve(10, .004, 1, stamp, 18, frame, .2, 0., {2., 3., 4.}, 0.,
					     grid, ring, {1., 0., 0., 0.});
		};
		track.advance(1, .004, .5, 1, 1, 18, 0., {});
		assert(packet(1, 1).session && !packet(1, 2).session);
		assert(!packet(5, 2).session && !packet(2, 2).session);
		assert(packet(4, 2).velocity_enu(0) == 2.);
		ring.push(2, {1.f, 0.f, 0.f, 0.f});
		ring.push(3, {1.f, 0.f, 0.f, -1.f});
		for (int frame : {1, 5}) {
			const auto r = packet(frame, 4);
			assert(r.session && fabs(r.velocity_enu(0) + 3.) < 1e-12);
			assert(fabs(r.velocity_enu(1) - 2.) < 1e-12 && r.velocity_enu(2) == 4.);
		}
		ring.reset();
		assert(!packet(5, 4).session);
	}
	{
		using Input = PositionReplay::Input;
		for (int code : {8, 9, 10, 16, 17, 18}) {
			static PositionReplay typed{};
			typed.reset();
			Input reports[2]{};
			for (unsigned j = 0; j < 20; ++j) {
				const uint64_t t = 1 + 4000ULL * j;
				const double speed = double(j);
				reports[0] = Input::fromEnu(1, t, code, 0, .1, .04, {speed, speed, speed});
				assert(typed.update(t, .004, .5, {0., 0., 980.665}, reports));
			}
			const auto &tr = typed.tracks[0];
			const int group = code % 8 == 0 ? 2 : (code % 8 == 1 ? 1 : 3);
			assert(tr.group == group && tr.delay > .119 && tr.delay < .121);
			assert((tr.td.value(0) > 0.) == (group != 1));
			assert((tr.td.value(1) > 0.) == (group != 1));
			assert((tr.td.value(2) > 0.) == (group != 2));
			reports[0] = Input::fromEnu(1, 80001, code < 16 ? code + 8 : code - 8, 0, .1, .04, {});
			assert(typed.update(80001, .004, .5, {}, reports));
			assert(!tr.group && !tr.count && tr.td.third.norm() == 0.);
		}
		for (int code : {0, 1, 2, 108, 109, 110, 116, 117, 118}) {
			assert(!Input::fromEnu(1, 1, code, 0, .1, .04, {}).session);
		}
		assert(!Input::fromEnu(1, 1, 18, 1, .1, .04, {}).session);
		static PositionReplay p{};
		const matrix::Vector3d force{0., 0., 980.665};
		PositionReplay::Input slots[2]{{1, 1, true, .1, {}}, {1, 1, false, .1, {}}};
		assert(p.gate(1., 5000000) == 1. && p.gate(0., 5000000) == .5);
		assert(p.gate(1., 5000001) == 1. && p.gate(0., 5000002) == 0.);
		p.reset();
		uint64_t now = 10000000;
		for (unsigned i = 0; i <= 1951; ++i, now += 4000) {
			slots[0].receipt = slots[1].receipt = 1 + i / 25;
			assert(p.update(now, .004, .5, force, slots));
			assert(p.tracks[0].health.mature == (i > 1950));
			assert(p.selection.selected.id == (i > 1950 ? 6 : -1));
		}
		slots[0] = {};
		assert(!p.update(now - 4000, .004, .5, force, slots));
		assert(p.selection.selected.id == 6);
		assert(p.update(now, .004, .5, force, slots) && p.selection.selected.id == 7);
		slots[1] = {};
		assert(p.update(now + 4000, .004, .5, force, slots) && p.selection.selected.id == -1);
		assert(p.aid.delayed_flu.norm() == 0.);
		p.reset();
		bool covered = true;
		p.history.read(0., 250., covered);
		assert(!covered && !p.locked && !p.epoch && !p.last);
		slots[0] = {1, now + 1, true, .1, {}};
		assert(p.update(now, .004, .5, force, slots) && !p.tracks[0].epoch);
		p.reset(now);
		assert(!p.update(now - 1, .004, .5, force, slots));
		assert(!p.last && !p.locked);
		assert(p.update(now + 3750000, .004, .5, force, slots));
		assert(p.epoch == now && p.last == now + 3750000);
		assert(p.gate(1., now + 7492500 - p.epoch) == 1.);
		assert(p.gate(0., now + 8000000 - p.epoch) == 0.);
		assert(!p.gyroReport(now + 8000001, 0, true));
		p.resetReference();
		assert(p.update(now, .004, .5, force, slots));
		assert(p.gate(1., now - p.last_error) == 1. && p.locked);
		assert(p.gyroReport(now, 1, true) && p.locked);
		assert(p.gyroReport(now, 0, false) && p.locked);
		assert(p.gyroReport(now + 2, 0, true) && !p.locked);
		assert(!p.update(now + 1, .004, .5, force, slots));
		assert(!p.gyroReport(now + 1, 0, true));
		assert(p.gyroReport(now + 3, 0, true) && p.last_error == now + 3);
		p.history.read(0., 250., covered);
		assert(covered && p.last == now);
		p.reset();
		assert(!p.reference_clock && !p.last_error && !p.referenceReady());
		slots[0] = {};
		p.resetReference();
		assert(p.phase == PositionReplay::Phase::aligned);
		for (unsigned i = 0; i < 2000 && !p.locked; ++i) {
			assert(p.update(now, .004, .5, force, slots));
			now += 4000;
		}
		assert(p.locked && p.phase == PositionReplay::Phase::scanned);
		assert(!p.update(now - 4000, .004, .5, force, slots) && !p.referenceReady());
		assert(p.gyroReport(now, 0, true));
		assert(p.update(now, .004, .5, force, slots) && !p.referenceReady());
		assert(p.update(now + 5000000, .004, .5, force, slots) && !p.locked);
		assert(p.update(now + 5004000, .004, .5, force, slots) && p.locked && !p.referenceReady());
		assert(p.update(now + 5008000, .004, .5, force, slots) && p.referenceReady());
		assert(p.gyroReport(now + 5012000, 0, true) && !p.locked && p.referenceReady());
		assert(p.update(now + 5012000, .004, .5, {}, slots) && p.referenceReady());
		p.resetReference();
		assert(!p.referenceReady() && !p.locked);
		p.resetTransfer();
		replay::Q correction{};
		assert(!p.update(now, .004, .5, force, slots));
		assert(!p.transferStep(true, 1, 6, .6, {}, {}, correction));
		assert(p.transfer_count == 3001 && !p.ins_fixed);
		for (int n = 3001; n < 4500; ++n) {
			assert(!p.transferStep(true, 1, 6, .8, {}, {}, correction));
		}
		assert(!p.transferStep(true, 1, 6, .8, {0., 0., 0., 0.}, {}, correction));
		assert(!p.ins_fixed && correction(0) == 1.);
		assert(p.transferStep(true, 1, 6, .8, {}, {0., 1., 0., 0.}, correction));
		assert(p.ins_fixed && correction(1) == -1. && p.phase == PositionReplay::Phase::aligned);
		assert(!p.transferStep(true, 1, 6, .8, {}, {}, correction));
		assert(p.update(now, .004, .5, force, slots) && p.phase == PositionReplay::Phase::scanned);
		p.resetReference();
		assert(!p.ins_fixed && !p.transfer_count);
	}
	{
		static replay::Grid grid{};

		for (unsigned i = 0; i < 512; ++i) {
			grid[i] = sin(M_PI * i / 256.);
		}

		AttitudeReplay startup{};
		HeadingReplay warming{};
		static PositionReplay aligned{};
		aligned.resetAcquisition();
		PositionReplay::Input absent[2]{};
		bool span{};
		double seed{};
		assert(!aligned.update(1, .004, .5, {}, absent));
		assert(!warming.referenceStep(aligned, {}, .004, grid, 1, false, seed));
		assert(!aligned.acquire(startup, 0, {}, {}, .004, .5f, true, grid));
		const matrix::Vector3d field{.2, 0., .4};
		const matrix::Vector3d down{0., 0., -980.665};
		assert(!startup.startDefault({}, down, .004, 10.f, true, grid));
		for (unsigned i = 0; i < 3000; ++i) {
			assert(aligned.acquire(startup, 1000 + 4000ULL * i, {}, down, .004, .5f, true, grid));
			aligned.history.read(1499., 1., span);
			assert(span == (i >= 1499));
			assert(startup.phase == i + 1 && !startup.pending_dt);
			const uint64_t now = 1000 + 4000ULL * i;
			assert(warming.sampleCalibrated(now, now - (i % 5) * 4000, .02, .004, .5,
							i < 1500 ? field : matrix::Vector3d{0., -.2, .4}, startup));
			assert(!warming.frames.initial_scan_done);
		}
		const auto &warm = warming.magnetic.slots[0].td.value;
		assert(warm(0) > 0. && warm(1) > 0. && warm(2) < 0.);
		assert(!startup.predict({}, down, .004, .5));
		assert(!aligned.acquire(startup, aligned.last, {}, down, .004, .5f, true, grid));
		assert(aligned.acquire(startup, 12001000, {}, down, .004, .5f, false, grid));
		assert(startup.phase == 3000 && !startup.pending_dt);
		assert(aligned.acquire(startup, 12005000, {}, down, .004, .5f, true, grid));
		assert(aligned.epoch == 1000 && aligned.last == 12001000);
		assert(startup.phase == 20000 && startup.pending_dt == .004 && startup.joint(0) == 1.);
		assert(!startup.startDefault({}, down, .004, .5f, true, grid));

		assert(warming.sampleCalibrated(12005000, 12001000, .02, .004, .5, {0., -.2, .4}, startup));
		assert(warming.referenceStep(aligned, startup.joint, .004, grid, 12005000, false, seed));
		assert(seed > 0. && seed < M_PI_2 && warming.frames.initial_scan_done);
		assert(!warming.sampleCalibrated(12009000, 12010000, .02, .004, .5, field, startup));
		assert(!warming.magnetic.roles.stamp[0]);
		assert(!aligned.update(12009000, .004, .5, {}, absent));
		assert(aligned.update(12005000, .004, .5, startup.flu(startup.force.value), absent));
		assert(!aligned.update(12005000, .004, .5, {}, absent));
		assert(aligned.history.read(1499., 1., span)(2) > 980. && span);
		aligned.resetAcquisition();
		aligned.history.read(0., 1., span);
		assert(!span && !aligned.last && !aligned.epoch);
		assert(!aligned.acquire(startup, 12009000, {}, down, .004, .5f, true, grid));

		AttitudeReplay transfer{};
		const PositionReplay::TransferInput ins{true, 1, 6, .8, {.8, 0., 0., .6}};
		assert(!aligned.acquireTransfer(transfer, 1, {}, down, .004, .5f, ins, grid));
		for (unsigned i = 0; i < 3000; ++i) {
			assert(aligned.acquire(transfer, i + 1, {}, down, .004, .5f, true, grid));
		}
		for (unsigned i = 3000; i < 4500; ++i) {
			assert(aligned.acquireTransfer(transfer, i + 1, {}, down, .004, .5f, ins, grid));
			assert(!transfer.pending_dt && !aligned.ins_fixed);
		}
		transfer.force.rate(0) = 1.;
		assert(aligned.acquireTransfer(transfer, 4501, {}, down, .004, .5f, ins, grid));
		assert(aligned.ins_fixed && transfer.pending_dt == .004 && transfer.force.value(0) == .008);
		assert(aligned.history.read(1499., 1., span)(2) > 980. && span);
		assert(aligned.update(4501, .004, .5, transfer.flu(transfer.force.value), absent));
		assert(aligned.history.read(0., 1., span)(0) == .008 && span);

		aligned.resetAcquisition();
		AttitudeReplay dual{};
		PositionReplay::Input receivers[2]{};
		for (unsigned i = 0; i <= 6450; ++i) {
			const uint64_t t = 1 + i * 4000ULL;
			if (i < 3000) {
				assert(aligned.acquire(dual, t, {}, down, .004, .5f, true, grid));
				continue;
			}
			if (i % 25 == 0) {
				receivers[0] = {1, t, false, .1, {}};
				receivers[1] = {1, t, true, .1, {}};
			}
			assert(aligned.acquireTransferFromPvt(dual, t, {}, down, .004, .5f, true, 1, {}, receivers, grid));
			assert(aligned.selection.selected.id == (i <= 4950 ? -1 : 7));
			assert(aligned.ins_fixed == (i == 6450));
		}
		assert(dual.pending_dt == .004 && aligned.alignment_tick == 25800001);

		AttitudeReplay imu{};
		const AttitudeReplay::Gains gains{.45, .1, 2., .01};
		const matrix::Vector3d force{50., 20., -980.665};
		constexpr double dt = .004;
		assert(!imu.correct(0., {}, nullptr, {}, gains, 1., grid));
		assert(!imu.predict({}, force, 0., .5));
		assert(!imu.predict({}, {NAN, 0., 0.}, dt, .5));
		assert(imu.predict({}, force, dt, .5));
		assert(!imu.predict({}, force, dt, .5));
		const auto first = imu.integral;
		const AttitudeReplay::Aid bad{{NAN, 0., 0.}, {}};
		assert(!imu.correct(0., {}, &bad, {}, gains, 1., grid));
		assert(imu.pending_dt == dt && imu.bias.norm() == 0.);
		auto gated = imu;
		assert(gated.correct(0., {}, nullptr, {M_PI / 180., 0., 0.}, gains, 1., grid));
		assert(gated.bias.norm() == 0.);
		assert(imu.correct(0., {}, nullptr, {}, gains, 1., grid));
		assert(imu.bias.norm() > 0. && (imu.integral - first).norm() == 0.);
		const auto bias = imu.bias;
		assert(imu.predict({}, force, dt, .5));
		assert((imu.integral - first).norm() > 0.);
		assert((imu.integral - AttitudeReplay::integrate(first, -bias * dt)).norm() == 0.);
		const auto change = imu.change;
		assert(imu.correct(.01, {}, nullptr, {}, gains, 0., grid));
		assert((imu.bias - bias).norm() == 0. && (imu.change.value - change.value).norm() == 0.);
		assert(!imu.correct(.01, {}, nullptr, {}, gains, 0., grid));
		imu = {};
		assert(!imu.initialized && imu.bias.norm() == 0. && imu.pending_dt == 0.);

		static PositionReplay position{};
		PositionReplay::Input empty[2]{};
		for (bool fixed : {false, true}) {
			HeadingReplay heading{};
			double yaw = 0.;
			if (fixed) {
				position.resetTransfer();
				assert(!heading.referenceStep(position, {}, dt, grid, 1, true, yaw));
				replay::Q correction{};
				for (int i = 0; i <= 1500; ++i) {
					assert(position.transferStep(true, 1, 6, .8, {}, {}, correction) == (i == 1500));
				}
			} else {
				position.resetReference();
			}
			heading.magnetic.roles.stamp[0] = 1;
			heading.magnetic.slots[0].td.value = {.3, .4, .1};
			assert(heading.referenceStep(position, {}, dt, grid, 10, true, yaw));
			assert(heading.frames.initial == 0 && heading.frames.magnetic_seeded);
			assert(fabs(yaw - (fixed ? 0. : atan2(.3, .4))) < 1.e-12);
			assert(!heading.referenceStep(position, {}, dt, grid, 10, true, yaw));
			assert(position.update(10, dt, .5, {0., 0., 980.665}, empty));
			auto &dao = heading.tracks[0];
			dao.device = 1;
			dao.score = .8;
			dao.angle = .25;
			assert(heading.referenceStep(position, {}, dt, grid, 4010, true, yaw));
			assert(heading.frames.dao_connected && heading.frames.initial == 3 && yaw == 0.);
			assert(fabs(heading.absolute_enu(3) - (fixed ? 0. : sin(.125))) < 1.e-8);
			assert(position.update(4010, dt, .5, {0., 0., 980.665}, empty));
			dao.angle = .35;
			assert(heading.referenceStep(position, {}, dt, grid, 8010, true, yaw));
			assert(fabs(yaw - .1 * 1.5 * dt * .8) < 1.e-15);
		}

		HeadingReplay roles{};
		auto &first_dao = roles.tracks[0];
		first_dao.slam = true;
		first_dao.device = 1;
		first_dao.score = .8;
		first_dao.angle = .25;
		assert(roles.step({}, dt, grid) == 0.);
		assert(roles.frames.selection.selected == 3 && roles.dao_fixed && !roles.frames.dao_connected);
		first_dao.angle = .35;
		assert(roles.step({}, dt, grid) > 0. && !roles.frames.dao_connected);
		first_dao.reject();
		assert(roles.step({}, dt, grid) == 0. && roles.frames.selection.selected == -1);
		auto &second_dao = roles.tracks[1];
		second_dao.device = 2;
		second_dao.score = .7;
		second_dao.angle = -.5;
		assert(roles.step({}, dt, grid) == 0. && roles.dao_fixed && roles.frames.dao_connected);
		const auto absolute = roles.absolute_enu;
		second_dao.reject();
		assert(roles.step({}, dt, grid) == 0. && !roles.dao_fixed && roles.frames.dao_connected);
		second_dao.device = 3;
		second_dao.score = .9;
		second_dao.angle = .5;
		assert(roles.step({}, dt, grid) == 0. && roles.absolute_enu(3) == absolute(3));

		static HeadingReplay chain{};
		static GyroHistory gyro{};
		MagneticReplay::Mount mount{};
		assert(!chain.mount(mount, NAN, 0.f, {}, grid));
		assert(!chain.sample(0, 10, 10, true, false, .02, .004, .5, {}, {}, mount));
		assert(chain.mount(mount, 0.f, 0.f, {}, grid));
		assert(chain.sample(0, 20, 20, true, false, .02, .004, .5, {.1, .2, .3}, {}, mount));
		assert(!chain.sample(3, 20, 20, true, false, .02, .004, .5, {}, {}, mount));

		DaoInput rx{17, 100.f, 0.f, 0.f, 0.f};
		rx.epoch = rx.stamp = 10;
		rx.east_cm = 100.;
		rx.available = true;
		auto &s = chain.tracks[1];
		auto observe = [&]() {
			return chain.observeDao(s, rx, gyro, {}, .004, 250., .5, 10, grid);
		};
		assert(!observe());
		gyro.push(10, {});
		gyro.push(20, {});
		assert(observe() && fabs(s.angle) < 1.e-12);
		s.td.rate = {1., 2., 3.};
		s.angle = .03;
		s.score = .8;
		chain.frames.selection.selected = 4;
		const double delta = chain.step({}, .004, grid);
		assert(fabs(delta - .03 * 1.5 * .004 * .8) < 1.e-15);
		assert(fabs(s.td.value(1) + 100. * sin(delta)) < 1.e-9);
		assert(s.td.value(2) == 100. && s.td.rate(1) == 2.);
		rx.available = false;
		assert(!observe() && !s.device && s.score == -1000.);
		rx.available = true;
		assert(chain.observeDao(s, rx, gyro, {}, .004, 250., .5, 10, grid, true));
		assert(s.slam && observe() && s.slam);
		rx.available = false;
		assert(!observe() && s.slam && !s.device);
		rx.available = true;
		assert(observe() && !s.slam);
		assert(!HeadingReplay::horizontal(30., 40., 100.));
		assert(HeadingReplay::horizontal(30., nextafter(40., 41.), 100.));
		assert(!HeadingReplay::horizontal(30., nextafter(40., 39.), 100.));
		MagneticReplay::Mount raw{};
		assert(!chain.observeDao(s, rx, gyro, {}, .004, 250., .5, 10, grid, false, &raw));
		assert(!s.device && s.reported);
		assert(chain.mount(raw, 0.f, 90.f, {}, grid));
		assert(!chain.observeDao(s, rx, gyro, {}, .004, 250., .5, 10, grid, true, &raw));
		assert(!s.device && !s.slam && s.td.rate.norm() == 0.);
		assert(chain.mount(raw, 5.f, -7.f, {}, grid));
		assert(chain.observeDao(s, rx, gyro, {}, .004, 250., .5, 10, grid, true, &raw));
		assert(s.device && s.slam && s.td.rate.norm() == 0.);
		assert(!chain.mount(raw, 0.f, 0.f, {0.f, 0.f, 0.f, 0.f}, grid));
		assert(!chain.observeDao(s, rx, gyro, {}, .004, 250., .5, 10, grid, false, &raw));
		assert(observe() && !s.slam);
		rx.forward = 0.f;
		rx.up = 100.f;
		assert(!observe());
	}
	{
		// ARM MS_AttitudeHeading +0x664..0x7b4, 50 Hz, both poles.
		static MagneticReplay bank{};
		const double ref[] = {-0x1.851eb851eb853p-3, -0x1.7115eb6c2f885p-3, -0x1.fa7d6a465aaf2p-4,
				      0x1.60de924aa4e6dp-6, 0x1.f612e42d0a541p-3
				     };

		for (unsigned i = 1; i <= 5; ++i) {
			const matrix::Vector3d v{.21 * i - .4, .2, .3};
			assert(bank.update(0, 100 * i, 100 * i, true, false, .02, .004, .5, v, v));
			assert(bank.slots[0].filtered(0) == ref[i - 1]);
		}
	}
	{
		MagneticReplay::Mount mount{};
		const matrix::Quatf zero{0.f, 0.f, 0.f, 0.f};
		assert(!mount.configure(0.f, 0.f, zero));
		assert(!mount.configure(NAN, 0.f, {}));
		assert(mount.configure(30.f, -20.f, {}));
		assert(mount.rotation(1) < 0. && mount.rotation(2) > 0. && mount.rotation(3) == 0.);
		static MagneticReplay bank{};
		const matrix::Vector3d v{.4, .1, .2};
		assert(bank.observeMounted(1, 10, 10, true, false, .02, .00125, .5, v, {}, mount));
		assert((bank.slots[1].td.value - mount.rotation.rotateVector(v)).norm() < 1.e-12);
		assert(!mount.configure(0.f, 0.f, zero));
		assert(!bank.observeMounted(1, 20, 20, true, false, .02, .00125, .5, v, {}, mount));
		assert(!bank.roles.stamp[1]);
		assert(bank.observeMounted(2, 20, 20, true, false, .02, .00125, .5, v, {}, mount));
		assert((bank.slots[2].td.value - v).norm() == 0.);
	}
	{
		static MagneticReplay bank{};
		const matrix::Vector3d v{.25, -.1, .4}, rotated{.1, .25, .4};
		auto feed = [&](uint64_t t, uint64_t stamp, double period, const matrix::Vector3d &r) {
			return bank.update(0, t, stamp, true, false, period, .00125, .5, v, r);
		};
		auto &slot = bank.slots[0];
		assert(feed(100, 100, .02, v));
		assert(feed(200, 100, .02, rotated));
		assert((slot.filtered - v).norm() == 0. && slot.td.third.norm() > 0.);
		assert(!feed(10000101, 100, .02, rotated));
		assert(feed(10000102, 10000102, .1, rotated));
		assert((slot.td.value - rotated).norm() == 0. && slot.td.third.norm() == 0.);
		assert(!feed(10000103, 10000103, NAN, rotated));
		assert(!bank.roles.stamp[0]);
		assert(!bank.update(3, 10, 10, true, false, .02, .00125, .5, v, rotated));
	}
	{
		static MagneticReplay bank{};
		auto &s = bank.slots[1];
		auto step = [&](uint64_t stamp, double x) {
			const matrix::Vector3d raw{x, 0., 0.};
			bank.observe(1, stamp, stamp, stamp != 0, false, .1, .00125, .5, raw, matrix::Quatd{});
			bank.finishHeading();
		};
		step(1, .5);
		assert(!s.have_point);
		step(2, 0.);
		assert(s.have_point && s.point(0) == 0.);
		step(3, .1);
		assert(s.point(0) == 0. && s.offset(0) == 0.);
		step(4, .11);
		assert(s.point(0) == .11 && fabs(s.offset(0) - .001) < 1.e-14);
		step(4, .11);
		assert(s.td.third(0) != 0. && s.offset(0) > 0.);
		step(0, 0.);
		assert(!s.have_point && fabs(s.offset(0) - .001) < 1.e-14);
		step(5, .6);
		assert(!s.have_point && fabs(s.td.value(0) - .599) < 1.e-14);
	}
	{
		HeadingFrames h{};
		HeadingFrames::MagneticRoles roles{};
		const matrix::Vector3d fields[3]{{.2, 0., 0.}, {0., -.5, 0.}, {0., .5, 0.}};
		roles.read(0, 10000100, 100, true, true);
		assert(roles.stamp[0] == 100 && roles.excluded == 1);
		roles.read(0, 10000101, 100, true, false);
		assert(!roles.stamp[0] && roles.excluded == 1);
		roles.read(0, 10000102, 10000102, false, false);
		assert(!roles.stamp[0] && roles.excluded == 1);
		roles.read(1, 10000102, 10000102, true, false);
		assert(h.scanMagnetic(roles, fields, false) == 1 && h.initial == 1);
		assert(h.magnetic_seeded && h.health == 50.f && fabs(h.correction(3) - sqrt(.5)) < 1.e-12);
		roles.read(0, 10000103, 10000103, true, false);
		assert(!roles.excluded && h.scanMagnetic(roles, fields, false) == -1 && h.initial == 1);
		h = {};
		assert(h.scanMagnetic(roles, fields, false) == 0);
		h = {};
		roles = {};
		assert(h.scanMagnetic(roles, fields, false) == -1 && h.initial_scan_done);
		roles.read(2, 99, 99, true, false);
		assert(h.scanMagnetic(roles, fields, false) == -1 && h.initial == -1);
		roles.read(3, 99, 99, true, true);
		assert(!roles.excluded);
	}
	{
		HeadingFrames h{};
		HeadingSelection::Source src[HeadingSelection::count]{};
		src[0].score = .75;
		h.selection = {1, .6};
		h.initial = 2;
		assert(!h.earlyMagnetic(src, 79999999, false, 0, false));
		assert(!h.earlyMagnetic(src, 80000000, true, 0, false));
		assert(!h.earlyMagnetic(src, 79999999, true, 1, false));
		src[0].score = .5;
		assert(!h.earlyMagnetic(src, 79999999, true, 0, false));
		assert(h.initial == 2 && h.health == -100.f);
		src[0].score = .75;
		assert(h.earlyMagnetic(src, 79999999, true, 0, false) == 1);
		assert(h.initial == 1 && h.health == 70.f && fabs(h.absolute(3) + sin(.3)) < 1.e-12);
		assert(h.correction(0) == 1. && h.selection.selected == 1);
		h.initial = 0;
		assert(!h.earlyMagnetic(src, 1, true, 0, false));
		h.initial = -1;
		h.selection.selected = -1;
		src[1].score = src[2].score = .8;
		assert(h.earlyMagnetic(src, 1, true, 0, true) == 7);
		assert(h.initial == -1 && h.absolute(0) == 1. && h.absolute(3) == 0.);
	}
	{
		NavigationCycle cycle{};
		InertialPrediction state{};
		NavigationErrors nav{};
		nav.phase = 7;

		for (unsigned j = 1; j <= 137; ++j) {
			nav.history.push({j, {1., 2., 3.}, {4., 5., 6.}});
		}

		const auto newest = nav.history.get_newest_index();
		cycle.horizontal.acquired = cycle.vertical.acquired = true;
		cycle.vertical.feedback.body_bias = {15., 20., 30.};
		assert(cycle.predictPx4(nav, state, {}, {1., -2., -9.80665}, .01));
		assert((state.previous - matrix::Vector3d{-200., 100., -30.}).norm() < 1.e-10);
		cycle.vertical.acquired = false;
		assert(cycle.predictPx4(nav, state, {}, {1., -2., -9.80665}, .01));
		assert(state.position(2) == 0. && state.velocity(2) == 0. && state.velocity(0) < 0.);
		for (unsigned j = 0; j < NavigationErrors::capacity; ++j) {
			const auto &past = nav.history[j];
			assert(past.position(0) == 1. && past.position(1) == 2. && past.position(2) == 0.);
			assert(past.velocity(0) == 4. && past.velocity(1) == 5. && past.velocity(2) == 0.);
		}

		assert(nav.phase == 7 && nav.history.get_newest_index() == newest && nav.lookup(0., 400.)->time_us == 137);
		cycle.horizontal.acquired = false;
		cycle.vertical.acquired = true;
		nav.history.push({138, {1., 2., 3.}, {4., 5., 6.}});
		assert(cycle.predictPx4(nav, state, {}, {}, .01));
		const auto *last = nav.lookup(0., 400.);
		assert(last && last->time_us == 138 && last->position(2) == 3. && last->velocity(2) == 6.);
		assert(last->position(0) == 0. && last->position(1) == 0. && last->velocity(0) == 0. && last->velocity(1) == 0.);
		cycle.vertical.feedback.body_bias(1) = NAN;
		assert(!cycle.predictPx4(nav, state, {}, {}, .01) && state.velocity.norm() == 0.);
	}
	using G = GlobalSelection;
	{
		static GyroHistory gyro;
		NavigationCycle cycle{};
		NavigationErrors nav{};
		InertialPrediction state{};
		GlobalPvtGate gates[2]{};
		GlobalErrorObserver peers[2]{};
		G::Slot bank[2]{};
		PvtInput gps{};
		gps.device = 7;
		gps.epoch = 100;
		gps.receipt = gps.state.last = 1000;
		gps.local.initialized = gps.result.available = gps.result.xyz = true;
		gps.local.interval = .05;
		gps.delay = 0.;
		nav.phase = 6;
		nav.gains.xy_s = 2.f;
		nav.altitude = 234.;
		nav.history.push({500, {}, {}});
		gyro.push(500, {});
		gyro.push(1000, {});
		state.velocity(0) = 12.;
		cycle.horizontal.acquired = cycle.vertical.acquired = true;
		cycle.vertical.feedback.body_bias(2) = 3.;
		cycle.observeReceiver(0, gates[0], peers[0], bank[0], gps, {}, nav, 400., 1000);
		assert(bank[0].z && peers[0].receiver);
		gps.closed = true;
		cycle.observeReceiver(1, gates[1], peers[1], bank[1], gps, {}, nav, 400., 1000);
		cycle.resetImu(2000, nav, state, gyro, gates, peers, bank);
		assert(!gyro.latest() && nav.history.empty() && !nav.phase && nav.gains.xy_s == 2.f && !nav.altitude);
		assert(!cycle.horizontal.acquired && !cycle.vertical.acquired && !cycle.vertical.feedback.body_bias.norm());
		assert(!state.velocity.norm() && !peers[0].receiver && !bank[0].global && !gates[0].stamp);
		gps.closed = false;
		assert(!gates[0].updateReceiver(gps, {}, peers[0], 2000));
		gps.receipt = gps.state.last = 2000;
		assert(!gates[1].updateReceiver(gps, {}, peers[1], 2000));
		PvtLever arm{};
		arm.forward = 10.f;
		arm.device = gps.device;
		arm.ready = true;
		arm.epoch = gps.epoch;
		arm.stamp = gps.receipt;
		arm.gyro_stamp = 1999;
		assert(!gates[0].updateReceiver(gps, arm, peers[0], 2000));
		arm.gyro_stamp = 2000;
		assert(gates[0].updateReceiver(gps, arm, peers[0], 2000) == 100);
		gps.epoch = 1500;
		gps.receipt = gps.state.last = 1999;
		assert(!gates[1].updateReceiver(gps, {}, peers[1], 2000));
		gps.receipt = gps.state.last = 2000;
		assert(gates[1].updateReceiver(gps, {}, peers[1], 2000) == 1500);
	}
	{
		static GyroHistory history;
		history.push(1, {});
		history.push(2, {});
		PvtInput gps{};
		gps.device = 41;
		gps.epoch = 1;
		gps.result.available = gps.result.xyz = gps.local.initialized = true;
		gps.local.interval = .05;
		PvtLever arm{};
		arm.forward = 12.f;
		gps.receipt = gps.state.last = 50001;
		arm.update(gps, history, {}, 1, false);
		assert(!arm.ready);
		history.push(100000, {});
		history.push(100001, {0.f, 0.f, 0.f, 1.f});
		gps.receipt = gps.state.last = 100001;
		arm.update(gps, history, {}, 1, false);
		assert(arm.ready && arm.velocity(1) == 480.);
		GlobalPvtGate gate{};
		GlobalErrorObserver peer{};
		gps.device = 42;
		assert(!gate.updateReceiver(gps, arm, peer, gps.receipt));
		gps.receipt = gps.state.last = 150001;
		arm.update(gps, history, {}, 1, false);
		assert(!arm.ready);
		gps.receipt = gps.state.last = 200001;
		arm.update(gps, history, {}, 1, false);
		assert(gate.updateReceiver(gps, arm, peer, gps.receipt) == gps.epoch);
		assert(gate.position(1) == 12. && gate.previous_velocity(1) == 0.);
	}
	G::Slot slots[G::count]{};
	{
		PvtInput input{};
		input.device = 17;
		input.epoch = 100;
		input.receipt = input.state.last = 100100;
		input.local.initialized = true;
		input.local.interval = .1;
		input.local.up = 1000.;
		input.result.available = input.result.xyz = true;
		input.result.up = -30.;
		input.result.z = 213.;
		PvtLever arm{};
		GlobalPvtGate gate{};
		GlobalErrorObserver peer{};
		NavigationErrors nav{};
		NavigationCycle cycle{};

		for (unsigned i = 1; i <= 120; ++i) {
			nav.history.push({i, {}, {}});
		}

		auto read = [&](uint64_t now) {
			cycle.observeReceiver(0, gate, peer, slots[0], input, arm, nav, 400., now);
			return slots[0].z;
		};
		assert(read(100100) && gate.z_lt_trust == 213. && gate.delay == input.delay);
		assert(gate.previous_velocity(2) == -30. && gate.delay != input.targetDelay());
		assert(read(2100100) && !gate.changed);
		assert(!read(2100101) && !peer.channel.group);
		input.receipt = input.state.last = 2200100;
		arm.forward = 10.f;
		assert(!read(input.receipt));
		arm.device = input.device;
		arm.epoch = input.epoch;
		arm.stamp = input.receipt;
		arm.gyro_stamp = input.receipt + 1;
		arm.ready = true;
		arm.velocity(2) = 42.;
		assert(!read(input.receipt));
		arm.gyro_stamp = input.receipt;
		assert(read(input.receipt) && gate.previous_velocity(2) == 42.);
		// Temporary loss keeps the map; terminal close retires the
		// complete snapshot even if the last compensation was valid.
		assert(slots[0].map.initialized && gate.map.initialized);
		input.result.available = false;
		assert(!read(input.receipt) && gate.map.initialized && !slots[0].global);
		input.result.available = true;
		input.closed = true;
		assert(!read(input.receipt) && !peer.receiver);
		assert(!slots[0].map.initialized && !gate.map.initialized && !gate.stamp);
		assert(gate.previous_velocity.norm() == 0. && !gate.delay && !gate.z_trust);
		input.closed = false;
		input.receipt = input.state.last = 2300100;
		arm = {};
		assert(!read(input.receipt));
		input.epoch = 2200200;
		input.local.lat0 = .75;
		assert(read(input.receipt) && peer.receiver == input.epoch);
		assert(slots[0].map.lat0 == .75 && gate.previous_velocity(2) == -30.);
		// New registration without seeing an end marker: never integrate across epochs.
		input.receipt = input.state.last = 2400100;
		input.epoch = 2300200;
		input.local.up = 500.;
		input.result.up = 0.;
		assert(read(input.receipt) && peer.receiver == input.epoch && gate.position(2) == 500.);
		input.epoch = 100;
		assert(!read(input.receipt));
		input.epoch = 2300200;
		input.device = 18;
		assert(!read(input.receipt));
		slots[0] = {};
	}
	{
		static GyroHistory history;
		matrix::Quatd out{};
		HeadingFrames frames{};
		assert(!NavigationCycle::delayedMax(history, 0., 800., frames, {}, out));
		assert(out(0) == 1. && out(3) == 0.);
		const matrix::Quatf raw{.8f, .6f, 0.f, 0.f};
		history.push(1, raw);
		history.push(2, raw);
		history.push(3, {});
		history.push(4, {});
		frames.absolute = HeadingFrames::up(.35);
		frames.correction = HeadingFrames::up(-.14);
		const matrix::Quatd tilt{.8, 0., .6, 0.};
		assert(NavigationCycle::delayedMax(history, .0025, 800., frames, tilt, out));
		const auto ned = frames.attitude(tilt * matrix::Quatd{raw(0), raw(1), 0., 0.});

		for (int i = 0; i < 3; ++i) {
			matrix::Vector3d frd{};
			frd(i) = 1.;
			const auto v = ned.rotateVector(frd);
			const matrix::Vector3d enu{v(1), v(0), -v(2)};
			assert((out.rotateVector({frd(0), -frd(1), -frd(2)}) - enu).norm() < 1.e-12);
		}
	}
	{
		NavigationCycle cycle{};
		NavigationErrors nav{};
		InertialPrediction state{};
		static GyroHistory history;
		GlobalPvtGate gate{};
		GlobalErrorObserver peer{};
		GlobalPvtGate::Packet pkt{};
		pkt.readable = pkt.available = pkt.xyz = true;
		pkt.interval = pkt.delay = .05;
		pkt.position = {1., 2., 3.};

		for (unsigned tick = 1; tick <= 1600; ++tick) {
			const uint64_t now = tick * 2500;
			history.push(now, {});
			pkt.stamp = 1 + (tick / 20) * 50000;
			gate.update(now, pkt);
			cycle.observe(15, gate, peer, slots[15], 1, nav, 400., now);
			auto result = cycle.step(nav, state, now, 400., 0., history, 400., {}, {});
			assert(nav.phase == tick % 10);
			assert(nav.history.get_newest().time_us == (tick / 10) * 25000);

			if (tick == 1600) {
				assert(result.xy.correct && result.z.correct && cycle.horizontal.selected == 15 && cycle.vertical.primary == 15);
			}
		}

		auto missing = cycle.step(nav, state, 4002500, 400., 0., history, 400., {}, {});
		assert(!missing.xy.correct && !missing.z.correct && missing.z.guarded && nav.phase == 1);
		slots[15] = {};
	}
	{
		static GyroHistory history;
		matrix::Quatd result{1., 0., 0., 0.};
		const matrix::Quatd heading{.8, 0., 0., .6}, tilt{.8, 0., .6, 0.};
		auto read = [&](double delay) { return history.attitude(delay, 400., heading, tilt, result); };
		history.push(1, {});
		assert(!read(0.));
		history.push(2, {.8f, .6f, 0.f, 0.f});
		assert(read(0.) && fabs(result(0) - .728) < 1.e-7 && fabs(result(1) - .096) < 1.e-7);
		assert(fabs(result(2) - .672) < 1.e-7 && fabs(result(3) - .096) < 1.e-7);
		const auto saved = result;
		assert(!read(.005) && !read(NAN));
		assert(!history.attitude(0., 400., heading, {0., 0., 0., 0.}, result));
		history.reset();
		assert(!read(0.) && (result - saved).norm() == 0.);
	}
	{
		GlobalPvtGate gate{};
		GlobalPvtGate::Packet p{};
		p.readable = p.available = true;
		p.interval = .05;
		p.position(2) = 50.;
		GlobalErrorObserver peer{};
		NavigationErrors nav{};
		auto tick = [&](unsigned stamp, unsigned session) {
			p.stamp = stamp;
			gate.updateZ(1000, p, GlobalPvtGate::Source::Relative);
			gate.observeDelayed(peer, slots[0], session, nav, 400., 1000);
			return slots[0].z;
		};
		assert(!tick(1, 1));
		nav.history.push({10, {0., 0., 10.}, {}});
		nav.history.push({20, {0., 0., 20.}, {}});
		assert(!tick(1, 1)); // Cold miss is not filled by a duplicate.
		assert(tick(2, 1) && peer.channel.previous(2) == 40.);
		nav.phase = 5;
		nav.history[0].position(2) = 999.;
		assert(tick(2, 1) && peer.channel.previous(2) == 40. && peer.channel.history_time == 10);
		assert(tick(3, 1) && peer.channel.previous(2) == 30.);
		assert(!tick(3, 2) && tick(4, 2));
		p.delay = 3.;
		assert(!tick(5, 2));
		p.delay = 0.;
		assert(tick(6, 2));
		nav.reset();
		assert(!tick(6, 2) && !peer.channel.group);
		slots[0] = {};
	}
	for (bool delayed : {false, true}) {
		NavigationErrors nav{};
		InertialPrediction state{};
		VerticalSelection rank{};
		VerticalSelection::Bank bank{};
		GlobalPvtGate gate[2]{};
		GlobalErrorObserver peers[2]{};
		NavigationErrors::Sample past{1, {100., 200., 5.}, {}};
		NavigationErrors::Channel live{};
		live.observe(1, 1, &past, {}, .0025, nav.gains);
		assert(!live.group);
		for (unsigned i = 0; delayed && i < 120; ++i) {
			nav.history.push(past);
		}

		unsigned captures = 0;

		for (unsigned t = 1; t <= 3000; ++t) {
			const bool loss = t >= 1300 && t < 1400;

			for (unsigned i = 0; i < 2; ++i) {
				GlobalPvtGate::Packet p{};
				p.readable = true;
				p.available = i || !loss;
				p.stamp = 1 + (t / 20) * 50000;
				p.interval = p.delay = .05;
				p.position = {NAN, NAN, 30.};
				gate[i].updateZ(t * 2500, p, i ? GlobalPvtGate::Source::Range : GlobalPvtGate::Source::Relative);
				if (delayed) {
					gate[i].observeDelayed(peers[i], slots[i], 1, nav, 400., t * 2500);

				} else {
					gate[i].observe(peers[i], slots[i], 1, &past, .0025, nav.gains, t * 2500);
				}

				bank[i] = {&peers[i], gate[i].wide, gate[i].z_trust, gate[i].z_lt_trust};
				assert(!slots[i].xy && slots[i].z == p.available && !slots[i].global);
				assert(!peers[i].stability.axis[0].present && !peers[i].stability.axis[1].present);
			}

			unsigned lookups = 0;
			const auto d = rank.correctBank(bank, nav, state, .0025, 400., 0.,
			[&](double delay) -> const matrix::Quatd * {
				assert(delay == .05);
				++lookups;
				return nullptr;
			});
			assert(lookups == unsigned(d.correct));
			captures += d.captured;

			if (t == 1300) {
				assert(peers[1].stability.axis[2].stable && d.guarded && !rank.acquired);
			}

			if (loss) {
				assert(!d.correct && !peers[0].channel.group);
			}

			if (d.correct) {
				assert(rank.primary == 0);
			}

			if (delayed) {
				nav.store(t * 2500, state);
			}
		}

		assert(captures == 2 && rank.acquired);
		const double previous = peers[1].channel.previous(2);
		assert(delayed || previous == 25.);
		GlobalFeedback change({1., 2., 3.}, {0., 0., 0.}, 0., 0., nav.gains);
		change.applyPeer(peers[1]);
		assert(peers[1].channel.previous(2) == previous - 3. && peers[1].channel.previous(0) == 0.);
		slots[0] = slots[1] = {};
	}
	{
		using S = GlobalPvtGate::Source;
		GlobalPvtGate::Packet p{};
		p.available = p.readable = true;
		p.interval = .05;
		p.stamp = 100;
		p.position = {12., 34., -50.};
		p.velocity = {1., 2., 100.};
		p.map.initialized = true;

		for (auto type : {S::Global, S::Relative, S::Range}) {
			GlobalPvtGate gate{};
			gate.updateZ(100, p, type);
			assert(gate.outer && gate.changed && gate.z && !gate.xy);
			assert(gate.global == (type == S::Global) && gate.wide == (type != S::Range));
			assert(gate.map.initialized == gate.wide && gate.previous_velocity.norm() == 0.);
			assert(gate.position(0) == 0. && gate.position(2) == -50.);
			gate.updateZ(2000100, p, type);
			assert(!gate.changed && gate.z);
			gate.updateZ(2000101, p, type);
			assert(gate.expired && !gate.z && !gate.wide && gate.position.norm() == 0.);
		}
	}
	{
		VerticalSelection rank{};
		VerticalSelection::Bank bank{};
		GlobalErrorObserver a{}, b{};
		NavigationErrors nav{};
		InertialPrediction state{};
		nav.history.push({1, {1., 2., 3.}, {4., 5., 6.}});

		for (auto *s : {&a, &b}) {
			s->channel.group = 3;
			s->stability.axis[2].present = true;
		}

		a.stability.axis[2].range[1] = {4., -2.};
		b.stability.axis[2].range[1] = {16., -4.};
		a.channel.position.rate(2) = 1.;
		b.channel.position.rate(2) = 41.;
		b.channel.delay = .2;
		bank[3] = {&a, true, 0., 200.};
		bank[7] = {&b, true, 30., 10.};
		auto step = [&]() { return rank.step(bank, nav, state, .0025, 400.); };

		for (int i = 1; i < 400; ++i) {
			auto waiting = step();
			assert(!waiting.correct && !rank.acquired);
		}

		auto ready = step();
		assert(ready.captured && ready.correct && rank.primary == 3 && rank.auxiliary == 7);
		const auto &entry = nav.history[nav.history.get_newest_index()];
		assert(entry.position(2) == 0. && entry.velocity(2) == 7. && entry.position(0) == 1.);
		assert(b.channel.previous(2) == .2 && b.channel.position.rate(2) == 40.);
		assert(rank.residual == 0. && fabs(nav.accumulated(2) - .000001875) < 1.e-12);
		auto held = step();
		assert(held.correct && rank.residual > .099);
		bank[3].wide = bank[7].wide = false;
		a.channel.position.rate(2) = -1.;
		const double before = nav.accumulated(2);
		auto dropped = step();
		assert(!dropped.correct && !dropped.guarded && !rank.acquired && rank.primary == 3);
		assert(nav.accumulated(2) == before - .0025 && rank.previous_auxiliary == -1);
		assert(!step().correct && nav.accumulated(2) == 0.);
		rank.acquired = true;
		b.stability.axis[2].stable = true;
		auto narrow = step();
		assert(narrow.guarded && !narrow.correct && !rank.acquired && rank.primary == -1);
		rank.acquired = true;
		rank.primary = 3;
		bank[3].wide = bank[7].wide = true;
		a.channel.group = b.channel.group = 0;
		auto lost = step();
		assert(lost.guarded && !lost.correct && !rank.acquired && rank.primary == -1);
		assert(rank.auxiliary == -1 && rank.residual == 0.);
		b.channel.group = 3;
		auto restarting = step();
		assert(!restarting.correct && rank.ticks == 1);
	}
	{
		HorizontalSelection rank{};
		HorizontalSelection::Bank slots_xy{};
		GlobalErrorObserver local{}, wide{};
		NavigationErrors nav{};
		InertialPrediction state{};

		for (auto *peer : {&local, &wide}) {
			peer->channel.group = 2;

			for (int i = 0; i < 2; ++i) {
				peer->stability.axis[i].present = peer->stability.axis[i].stable = true;
			}
		}

		local.stability.axis[0].range[1] = {10., 0.};
		wide.stability.axis[0].range[1] = {6., 0.};
		slots_xy[2] = {&local, false, 1.};
		slots_xy[9] = {&wide, true, 1.};
		auto step = [&](uint64_t now) { return rank.step(slots_xy, nav, state, now, .0025, 400.); };

		for (unsigned i = 1; i < 400; ++i) {
			auto waiting = step(i * 2500);
			assert(!waiting.correct && !rank.acquired);
		}

		auto ready = step(1000000);
		assert(ready.captured == 9 && ready.correct && rank.selected == 2);
		assert(state.velocity(0) == 3. && local.channel.velocity.value(0) == -3.);
		local.stability.axis[0].stable = false;
		auto switched = step(1002500);
		assert(switched.correct && rank.selected == 9);
		wide.channel.group = 0;
		auto lost = step(1005000);
		assert(!lost.correct && rank.acquired && rank.selected == -1);
		auto boundary = step(4005000);
		assert(!boundary.correct && rank.acquired);
		auto expired = step(4005001);
		assert(!expired.correct && !rank.acquired);
		wide.channel.group = 2;
		auto recovering = step(4007500);
		assert(!recovering.correct && rank.capture.ticks == 1);
	}
	{
		NavigationErrors nav{};
		InertialPrediction state{};
		GlobalErrorObserver source{};
		source.channel.group = 2;
		source.channel.delay = .2;
		source.channel.velocity.value = {10., 10., 0.};
		auto &x = source.stability.axis[0];
		auto &y = source.stability.axis[1];
		x.present = y.present = true;
		x.range[1] = {15., -15.};
		y.range[1] = {0., 0.};
		HorizontalFeedback h{};
		h.peak = {60., 60.};
		nav.accumulated = {500., 500., 4.};
		const auto f = h.prepare(nav, source, .0025, true);
		assert(fabs(f.shift(0) - .2994375) < 1.e-12 && fabs(f.shift(1) - .375) < 1.e-12);
		assert(fabs(f.velocity(0) - .05) < 1.e-12 && f.velocity(0) == f.velocity(1));
		assert(fabs(h.peak(0) - 59.8875) < 1.e-12 && fabs(h.peak(1) - 59.925) < 1.e-12);

		HorizontalCapture capture{};
		nav.history.push({1, {1., 2., 3.}, {4., 5., 6.}});
		assert(!capture.step(h, nav, state, nullptr, &source, 400.));
		x.range[1] = {70., -50.};
		assert(!capture.step(h, nav, state, nullptr, &source, 400.) && capture.ticks == 0);
		x.range[1] = {70., -49.};

		for (int i = 1; i <= 400; ++i) {
			const bool ready = capture.step(h, nav, state, nullptr, &source, 400.);
			assert(ready == (i == 400));
		}

		capture.applyPeer(source);
		const auto &entry = nav.history[nav.history.get_newest_index()];
		assert(entry.position(0) == 0. && entry.position(2) == 3. && entry.velocity(0) == 14.5);
		assert(state.velocity(0) == 10.5 && nav.accumulated(2) == 4.);
		assert(source.channel.previous(0) == 2.1 && source.channel.velocity.value(0) == -.5);
	}
	{
		NavigationErrors nav{};
		InertialPrediction state{};
		GlobalErrorObserver source{};
		VerticalFeedback z{};
		source.channel.group = 3;
		source.channel.delay = .2;
		source.channel.velocity.value(2) = 4.;
		source.channel.velocity.rate(2) = 30.;
		auto &axis = source.stability.axis[2];
		axis.present = true;
		axis.range[1] = {15., -15.};
		axis.range[2] = {12., -12.};
		nav.accumulated(2) = 900.;
		const matrix::Quatd roll90{sqrt(.5), sqrt(.5), 0., 0.};
		const auto f = z.prepare(nav, source, .0025, 0., &roll90);
		assert(fabs(f.acceleration_z + .004) < 1.e-14);
		assert(fabs(z.body_bias(1) + .004) < 1.e-14 && z.body_bias(2) == 0.);
		assert(fabs(f.velocity(2) - .0033) < 1.e-14);
		f.apply(state, nav, .0025);
		f.applyPeer(source);
		assert(fabs(state.position(2) - .07492) < 1.e-12);
		assert(fabs(source.channel.velocity.rate(2) - 29.996) < 1.e-12);

		axis.range[2] = {13., -12.};
		assert(z.prepare(nav, source, .0025, 0., nullptr).acceleration_z == 0.);
		axis.range[2] = {12., -12.};
		axis.range[1] = {3., 2.};
		assert(fabs(z.prepare(nav, source, .0025, 2., nullptr).acceleration_z + .016) < 1.e-14);
		assert(z.positive && fabs(z.body_bias(2) + .016) < 1.e-14);
	}
	{
		NavigationErrors nav{};
		InertialPrediction state{};
		nav.phase = 5;
		nav.history.push({1, {5., 6., 7.}, {8., 9., 10.}});
		GlobalFeedback feedback({1., 2., 3.}, {4., 5., 6.}, 7., .2, nav.gains);
		feedback.apply(state, nav, .0025);
		assert(fabs(state.position(2) - 3.14) < 1.e-12 && fabs(state.velocity(2) - 4.6) < 1.e-12);
		auto &entry = nav.history[nav.history.get_newest_index()];
		assert(fabs(entry.position(2) - 10.82125) < 1.e-12 && fabs(entry.velocity(2) - 14.95) < 1.e-12);
		assert(!nav.history[nav.history.prev(nav.history.get_newest_index())].time_us);

		GlobalPvtGate gate{};
		GlobalPvtGate::Packet packet{};
		packet.readable = packet.available = packet.xyz = true;
		packet.interval = packet.delay = .1;
		packet.stamp = 123;
		packet.position = {10., 20., 30.};
		gate.update(123, packet);
		GlobalErrorObserver peer{};
		NavigationErrors::Sample past{};

		for (unsigned tick = 1; tick <= 1500; ++tick) {
			gate.observe(peer, slots[0], 1, &past, .0025, nav.gains, tick);
		}

		auto &axis = peer.stability.axis[2];
		const double hi = axis.range[2].hi;
		const double stored = axis.offset;
		feedback.applyPeer(peer);
		assert(fabs(peer.channel.previous(2) - 26.4) < 1.e-12);
		assert(peer.channel.velocity.rate(2) == 7. && axis.range[2].hi == hi + 7.);
		assert(axis.time == 1500 && axis.offset == stored);
		assert(peer.channel.bounds[2].high == axis.range[1].hi);
		slots[0] = {};
	}
	{
		GlobalPvtGate gate{};
		GlobalPvtGate::Packet p{};
		p.available = p.readable = p.xyz = true;
		p.map.initialized = true;
		p.interval = .1;
		p.velocity = {3., 4., 5.};
		p.stamp = 100;
		GlobalErrorObserver chain{};
		NavigationErrors::Sample delayed{};
		auto tick = [&](uint64_t now) {
			gate.update(now, p);
			gate.observe(chain, slots[0], 1, &delayed, .0025, {}, now);
			return G::select(slots);
		};
		assert(tick(100).xyz.index == 0);
		assert(fabs(gate.position(0) - .2979) < 1.e-12);
		p.xyz = false;
		p.xy_trust = 77.;
		assert(tick(2000100).xyz.index == 0 && !gate.changed && slots[0].xy_trust == 0.);
		assert(tick(2000101).xy.index == -1 && gate.expired && gate.global && !chain.channel.group);
		p.stamp = 2000102;
		assert(tick(p.stamp).xy.index == 0 && !slots[0].z && slots[0].xy_trust == 77.);
		p.xyz = true;
		p.stamp += 100000;
		assert(tick(p.stamp).xyz.index == 0 && fabs(gate.position(2) - .4965) < 1.e-12);
		p.available = false;
		assert(tick(p.stamp).xy.index == -1 && !gate.global);
		slots[0] = {};
	}
	GlobalErrorObserver observer{};
	NavigationErrors::Sample past{};
	NavigationErrors::Gains cfg{};

	for (unsigned t = 1; t <= 1500; ++t) {
		observer.observe(1, 3, &past, {1., 2., 3.}, .0025, cfg, t, false);
	}

	observer.observe(1, 2, &past, {1., 2., 0.}, .0025, cfg, 1501, false);
	assert(observer.stability.axis[0].time == 1501 && !observer.stability.axis[2].present);
	observer.observe(0, 0, nullptr, {}, .0025, cfg, 1502, false);
	assert(observer.stability.axis[2].time == 1500);
	observer.observe(2, 3, &past, {4., 5., 6.}, .0025, cfg, 1503, false);
	assert(observer.stability.axis[2].time == 0 && observer.channel.previous(2) == 6.);
	cfg.z_pos_fil = NAN;
	observer.observe(2, 3, &past, {}, .0025, cfg, 1504, false);
	assert(!observer.stability.axis[0].present && !observer.channel.group);

	GlobalStability producer{};

	for (int i = 0; i < 3; ++i) {
		auto &a = producer.axis[i];

		for (unsigned tick = 1; tick <= 1500; ++tick) {
			a.update(.0025, tick, true, false, i == 2, 50. + i, 0., 0., 0.);
		}

		assert(a.stable && a.time == 1500 && fabs(a.offset - 50. - i) < 1.e-10);
		a.update(.0025, 1501, true, false, i == 2, 999., 0., 0., 0.);
		assert(a.stable == (i == 2));
		const uint64_t last = i == 2 ? 1501 : 1500;
		assert(a.time == last);
		a.update(.0025, 1502, true, false, i == 2, 999., 40., 0., 0.);
		assert(!a.stable && a.time == last);
		a.update(.0025, 1503, false, false, i == 2, 0., 0., 0., 0.);
		assert(!a.present && a.time == last);
		a.update(.0025, 1504, true, false, i == 2, 999., 0., 0., 0.);
		assert(a.present && !a.stable && a.time == last && a.health > 199.);

		for (bool wide : {false, true}) {
			for (double width : {4.99, 5., 9., 9.01, 14.99, 15., 27., 27.01}) {
				a.stable = width == 9. || width == 27. || width == 9.01 || width == 27.01;
				a.range[0] = a.range[1] = {width, -width * .0075 / .9925};
				a.update(.0025, 1505, true, wide, i == 2, width, width, width, 0.);
				const double limit = wide ? 27. : 9.;
				assert(a.stable == (width < (wide ? 15. : 5.) || (width == limit && i == 2)));
			}
		}
	}

	producer.copyTo(slots[0]);
	assert(GlobalSelection::select(slots).xyz.index == -1);
	slots[0].global = slots[0].xy = slots[0].z = true;
	slots[0].xy_trust = slots[0].z_trust = 1.;
	auto result = G::select(slots);
	assert(result.xyz.index == 0 && result.xyz_offset(0) == producer.axis[0].offset);
	assert(result.z_offset == producer.axis[2].offset);
	slots[0] = {};
	for (unsigned i : {1U, 6U, 7U, 8U}) {
		auto &s = slots[i];
		s.global = i != 1;
		s.xy = i != 8;
		s.z = i != 6;
		s.lt_health = {3., 4., 1.};
		s.xy_trust = s.z_trust = i == 7 ? 50. : 1.;
		s.map.initialized = true;
		s.offset = {10. * i, 20. * i, 30. * i};
	}

	auto best = G::select(slots);
	assert(best.xy.index == 6 && best.z.index == 8 && best.xyz.index == 7);
	HomeReference home;
	HomeReference::Sensor sensors[16]{};
	HomeReference::Input in{};
	in.useGlobal(best, {-60., -120.});
	auto snapshot = home.update(in, sensors);
	assert(snapshot.global_updated && snapshot.lat_lon.norm() < 1e-9);
	GlobalTarget::Reference ref{};
	ref.useGlobal(best);
	mavlink_set_position_target_global_int_t p{};
	p.coordinate_frame = MAV_FRAME_GLOBAL_INT;
	p.alt = 4.f;
	HeightControl::Input z{};
	HorizontalControl::Input xy{};
	QuadRateLoop::AngleTarget yaw{};
	OffboardTimeout::Refresh groups{};
	auto decode = [&]() { return GlobalTarget::decode(p, ref, z, yaw, xy, groups); };
	assert(decode() == GlobalTarget::Result::Ready);
	assert(fabs(z.goal - 160.) < 1e-9 && fabs(xy.goal(0) + 70.) < 1e-9 && fabs(xy.goal(1) + 140.) < 1e-9);
	slots[7].global = false;
	best = G::select(slots);
	assert(best.xyz.index < 0 && best.xy.index == 6 && best.z.index == 8);
	ref.useGlobal(best);
	assert(decode() == GlobalTarget::Result::MissingReference && !groups.z && !groups.xy);
	slots[7] = slots[6];
	assert(G::select(slots).xy.index == 6);
	slots[6].xy_trust = NAN;
	assert(G::select(slots).xy.index == 7);
	slots[7].xy_trust = 99999994.;
	assert(G::select(slots).xy.index < 0);
}
