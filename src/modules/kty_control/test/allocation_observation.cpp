// Host-only: calculation diagnostics must neither emit commands nor certify delivery.
#include <ControlAllocationPseudoInverse.hpp>
#include <atomic>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <new>
#include <thread>

using Record = KtyAllocationSnapshot;
using Allocator = ControlAllocationPseudoInverse;

struct Projection : Allocator {
	using Allocator::updatePseudoInverse;
};

static void configure(Allocator &a, int count)
{
	matrix::Matrix<float, 6, 16> e{};
	for (int i = 0; i < count; ++i) { e(5, i) = -1.f; }
	a.setEffectivenessMatrix(e, {}, {}, count, true);
	matrix::Vector<float, 6> demand{};
	demand(5) = -float(count) * .125f;
	a.setControlSetpoint(demand);
}

static void check(const Record &r)
{
	assert(r.sequence && r.instance && r.calculation && r.revision);
	assert(!r.sequential && r.airmode == -1);
	assert(r.count > 0 && r.count <= Record::slots);
	assert(r.control[5] == -float(r.count) * .125f);

	for (int i = 0; i < r.count; ++i) {
		assert(r.effectiveness[5 * Record::slots + i] == -1.f);
		assert(r.minimum[i] == 0.f && r.maximum[i] == 1.f && r.actuator_trim[i] == 0.f);
		assert(fabsf(r.mix[i * Record::axes + 5] * r.control[5] - r.raw[i]) < 1.e-5f);
		assert(fabsf(r.raw[i] - float(r.count) * .125f) < 1.e-5f);
	}
}

int main()
{
	Record r{};
	Projection projection;
	configure(projection, 4);
	projection.updatePseudoInverse();
	assert(!Record::readAfter(0, r));

	alignas(Allocator) unsigned char storage[sizeof(Allocator)];
	auto *a = new(storage) Allocator;
	configure(*a, 4);
	a->allocate();
	assert(Record::readAfter(0, r));
	check(r);
	const auto first = r.instance;
	assert(Record::matchesLayout(4, first, 1));
	assert(!Record::matchesLayout(4, first + (1ULL << 32), 1));
	assert(!Record::matchesLayout(4, first, 1 + (1ULL << 32)));
	assert(r.revision == 1 && r.calculation == 1);
	configure(*a, 8);
	configure(*a, 4);
	assert(!Record::readAfter(r.sequence, r) && r.instance == first && r.revision == 1);
	a->allocate();
	assert(!Record::matchesLayout(4, first, 1));
	assert(Record::matchesLayout(4, first, 3));
	assert(Record::readAfter(r.sequence, r) && r.instance == first && r.revision == 3 && r.calculation == 2);
	check(r);
	Allocator copy(*a);
	copy.allocate();
	assert(Record::readAfter(r.sequence, r) && r.instance != first && r.calculation == 1);
	const auto second = r.instance;
	assert(!Record::matchesLayout(4, first, 3));
	a->~Allocator();
	a = new(storage) Allocator;
	configure(*a, 6);
	a->allocate();
	assert(Record::readAfter(r.sequence, r) && r.instance != first && r.instance != second);
	assert(r.revision == 1 && r.calculation == 1);
	check(r);
	a->~Allocator();
	assert(!Record::readAfter(r.sequence, r));

	Allocator solo;
	configure(solo, 8);
	solo.allocate();
	assert(Record::readAfter(r.sequence, r));
	const auto destination = r.instance;
	solo = copy;
	solo.allocate();
	assert(Record::readAfter(r.sequence, r) && r.instance == destination && r.count == 4);
	assert(r.revision == 2 && r.calculation == 2);
	check(r);

	// A busy reader must not displace the only writer.
	const auto before = r.sequence;
	std::atomic<bool> complete{};
	std::thread single([&]() {
		for (int i = 0; i < 30000; ++i) { solo.allocate(); }

		complete.store(true);
	});

	while (!complete.load()) {
		assert(Record::matchesLayout(4, destination, 2));
		if (Record::readAfter(r.sequence, r)) { check(r); }
	}

	single.join();
	if (Record::readAfter(r.sequence, r)) { check(r); }
	assert(r.sequence == before + 30000 && !Record::missedWrites());

	const auto start = r.sequence;
	const auto drops = Record::missedWrites();
	std::atomic<unsigned> done{};
	std::atomic<bool> go{};
	constexpr unsigned iterations = 50000;
	auto worker = [&](int count) {
		Allocator local;
		configure(local, count);
		while (!go.load()) { std::this_thread::yield(); }

		for (unsigned i = 0; i < iterations; ++i) {
			local.allocate();
			assert(fabsf(local.getActuatorSetpoint()(0) - float(count) * .125f) < 1.e-5f);
		}

		++done;
	};
	std::thread left(worker, 4), right(worker, 8);
	uint64_t id[2]{}, call[2]{};
	go.store(true);

	do {
		if (Record::readAfter(r.sequence, r)) {
			check(r);
			assert(r.count == 4 || r.count == 8);
			const int index = r.count == 4 ? 0 : 1;
			assert(r.instance != id[1 - index] && (!id[index] || r.instance == id[index]));
			assert(r.calculation > call[index]);
			id[index] = r.instance;
			call[index] = r.calculation;
		}
	} while (done.load() < 2);

	left.join();
	right.join();
	if (Record::readAfter(r.sequence, r)) { check(r); }

	const unsigned missed = Record::missedWrites() - drops;
	assert(r.sequence - start + missed == 2 * iterations);
	printf("PASS projection, ABA, copy, address reuse; concurrent calls=%u stored=%llu missed=%u record=%zu bytes\n",
	       2 * iterations, (unsigned long long)(r.sequence - start), missed, sizeof(r));
}
