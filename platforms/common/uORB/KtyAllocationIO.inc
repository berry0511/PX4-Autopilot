// Single writer per allocator object, including construction/destruction.
// Slots outlive owners. Only the owner accesses pending; readers pin a copy.
namespace
{
struct AllocationSlot {
	px4::atomic<uintptr_t> base{};
	px4::atomic<uintptr_t> extent{};
	px4::atomic<uintptr_t> callback{};
	px4::atomic_bool writing{};
	px4::atomic<int> pinned{};
	px4::atomic<int> published{};
	KtyAllocationIO pending{};
	KtyAllocationIO copies[2]{};

	void commit()
	{
		writing.store(true);
		const int index = pinned.load() == 1 ? 1 : 0;
		++pending.sequence;
		copies[index] = pending;
		published.store(index);
		writing.store(false);
	}
};

AllocationSlot observers[KtyAllocationIO::capacity]{};
px4::atomic<unsigned> untracked_owners{};

AllocationSlot *ownerOf(const void *endpoint)
{
	const auto address = reinterpret_cast<uintptr_t>(endpoint);

	for (auto &slot : observers) {
		const auto begin = slot.base.load();

		if (begin && address >= begin && address - begin < slot.extent.load() && slot.base.load() == begin) {
			return &slot;
		}
	}

	return nullptr;
}

template<class T>
KtyAllocationIO::Stamp stamp(const void *data, unsigned generation)
{
	if (!data) { return {}; }

	const auto &msg = *static_cast<const T *>(data);
	return {msg.timestamp, msg.timestamp_sample, generation};
}
}

void KtyAllocationIO::bind(const void *owner, size_t size, const void *callback)
{
	const auto address = reinterpret_cast<uintptr_t>(owner);
	const auto key = reinterpret_cast<uintptr_t>(callback);

	if (!address || key < address || key - address >= size) { return; }

	for (auto &slot : observers) {
		uintptr_t empty = 0;

		if (slot.callback.compare_exchange(&empty, key)) {
			const auto seq = slot.pending.sequence;
			const auto id = slot.pending.instance + 1;
			slot.pending = {};
			slot.pending.sequence = seq;
			slot.pending.instance = id;
			slot.pending.active = true;
			slot.extent.store(size);
			slot.base.store(address);
			slot.commit();
			return;
		}
	}

	untracked_owners.fetch_add(1);
}

void KtyAllocationIO::unbind(const void *callback)
{
	for (auto &slot : observers) {
		if (slot.callback.load() == reinterpret_cast<uintptr_t>(callback)) {
			slot.base.store(0);
			slot.pending.active = false;
			slot.commit();
			slot.callback.store(0);
			return;
		}
	}
}

unsigned KtyAllocationIO::untracked()
{
	return untracked_owners.load();
}

bool KtyAllocationIO::readAfter(unsigned index, uint64_t previous, KtyAllocationIO &out)
{
	if (index >= capacity) { return false; }

	auto &slot = observers[index];
	const int current = slot.published.load();
	int empty = 0;

	if (!slot.pinned.compare_exchange(&empty, current + 1)) { return false; }

	const bool newer = !slot.writing.load() && slot.published.load() == current && slot.copies[current].sequence > previous;

	if (newer) { out = slot.copies[current]; }

	slot.pinned.store(0);
	return newer;
}

void KtyAllocationIO::poll(const void *callback, const void *data, unsigned generation)
{
	for (auto &slot : observers) {
		if (slot.callback.load() == reinterpret_cast<uintptr_t>(callback)) {
			auto &r = slot.pending;
			const auto seq = r.sequence;
			const auto id = r.instance;
			const auto cycle = r.cycle + 1;
			r = {};
			r.sequence = seq;
			r.instance = id;
			r.active = true;
			r.cycle = cycle;
			r.torque_read = data != nullptr;
			r.torque = stamp<vehicle_torque_setpoint_s>(data, generation);
			slot.commit();
			return;
		}
	}
}

void KtyAllocationIO::thrust(const void *endpoint, const void *data, unsigned generation, bool advanced)
{
	if (auto *slot = ownerOf(endpoint)) {
		auto &r = slot->pending;
		r.thrust_attempted = true;
		r.thrust_read = data != nullptr;
		r.thrust_advanced = data && advanced;
		r.thrust_input = stamp<vehicle_thrust_setpoint_s>(data, generation);
		slot->commit();
	}
}

bool KtyAllocationIO::owns(const void *endpoint)
{
	return ownerOf(endpoint) != nullptr;
}

void KtyAllocationIO::motors(const void *endpoint, const void *data, bool ok, unsigned before, unsigned after)
{
	if (auto *slot = ownerOf(endpoint)) {
		auto &r = slot->pending;
		r.output_attempted = true;
		r.api_success = ok;
		r.generation_known = ok && after != 0 && after - before == 1u;
		r.output = stamp<actuator_motors_s>(data, r.generation_known ? after : 0);
		slot->commit();
	}
}
