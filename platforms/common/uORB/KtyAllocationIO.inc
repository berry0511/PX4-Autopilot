// Single writer per allocator object, including construction/destruction.
// Slots outlive owners. Only the owner accesses pending; readers pin a copy.
namespace
{
struct AllocationSlot {
	px4::atomic<uintptr_t> base{};
	px4::atomic<uintptr_t> extent{};
	px4::atomic<uintptr_t> callback{};
	px4::atomic<unsigned> token{};
	px4::atomic_bool writing{};
	px4::atomic<int> pinned{};
	px4::atomic<int> published{};
	KtyAllocationIO pending{};
	KtyAllocationIO copies[2]{};
	px4::atomic<int> output_pinned{};
	px4::atomic<int> output_published{};
	KtyAllocationIO outputs[2]{};

	bool begin()
	{
		bool idle = false;
		return writing.compare_exchange(&idle, true);
	}

	void commit()
	{
		const int index = pinned.load() == 1 ? 1 : 0;
		++pending.sequence;
		copies[index] = pending;
		published.store(index);

		if (pending.output_attempted && pending.active) {
			const int output = output_pinned.load() == 1 ? 1 : 0;
			outputs[output] = pending;
			output_published.store(output);
		}

		writing.store(false);
	}
};

AllocationSlot observers[KtyAllocationIO::capacity]{};
px4::atomic<unsigned> untracked_owners{};

AllocationSlot *claim(unsigned token)
{
	if (!token) { return nullptr; }

	auto &slot = observers[token % KtyAllocationIO::capacity];

	if (!slot.begin()) { return nullptr; }

	if (slot.token.load() == token) { return &slot; }

	slot.writing.store(false);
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

	for (unsigned i = 0; i < capacity; ++i) {
		auto &slot = observers[i];
		uintptr_t empty = 0;

		if (slot.callback.compare_exchange(&empty, key)) {
			// An old diagnostic write can outlive retirement. Do not
			// wait for it or recycle its token, even at wraparound.
			if (!slot.begin()) {
				slot.callback.store(0);
				continue;
			}

			if (slot.pending.instance >= UINT32_MAX / capacity) {
				slot.writing.store(false);
				slot.callback.store(0);
				continue;
			}

			const auto seq = slot.pending.sequence;
			const auto id = slot.pending.instance + 1;
			slot.pending = {};
			slot.pending.sequence = seq;
			slot.pending.instance = id;
			slot.pending.active = true;
			slot.extent.store(size);
			slot.base.store(address);
			slot.token.store(static_cast<unsigned>(id) * capacity + i);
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
			slot.token.store(0);
			slot.base.store(0);

			if (slot.begin()) {
				slot.pending.active = false;
				slot.commit();
			}

			slot.callback.store(0);
			return;
		}
	}
}

unsigned KtyAllocationIO::untracked()
{
	return untracked_owners.load();
}

bool KtyAllocationIO::readAfter(unsigned index, uint64_t previous, KtyAllocationIO &out, bool output_only)
{
	if (index >= capacity) { return false; }

	auto &slot = observers[index];
	auto &published = output_only ? slot.output_published : slot.published;
	auto &pinned = output_only ? slot.output_pinned : slot.pinned;
	const auto *copies = output_only ? slot.outputs : slot.copies;
	const int current = published.load();
	int empty = 0;

	if (!pinned.compare_exchange(&empty, current + 1)) { return false; }

	const bool newer = !slot.writing.load() && published.load() == current && copies[current].sequence > previous;

	if (newer) {
		out = copies[current];
		out.active = out.active && slot.token.load() == out.instance * capacity + index;
	}

	pinned.store(0);
	return newer;
}

// Capture before entering uORB, not on return: another allocator
// can be constructed at precisely the same address in the meantime.
unsigned KtyAllocationIO::ticket(const void *endpoint, bool callback)
{
	const auto address = reinterpret_cast<uintptr_t>(endpoint);

	for (auto &slot : observers) {
		const unsigned token = slot.token.load();
		const auto base = slot.base.load();

		if (token && base && address >= base && address - base < slot.extent.load()
		    && (!callback || slot.callback.load() == address) && slot.token.load() == token) {
			return token;
		}
	}

	return 0;
}

void KtyAllocationIO::poll(unsigned token, const void *data, unsigned generation)
{
	if (auto *slot = claim(token)) {
		auto &r = slot->pending;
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
		slot->commit();
	}
}

void KtyAllocationIO::thrust(unsigned token, const void *data, unsigned generation, bool advanced)
{
	if (auto *slot = claim(token)) {
		auto &r = slot->pending;
		r.thrust_attempted = true;
		r.thrust_read = data != nullptr;
		r.thrust_advanced = data && advanced;
		r.thrust_input = stamp<vehicle_thrust_setpoint_s>(data, generation);
		slot->commit();
	}
}

void KtyAllocationIO::motors(unsigned token, const void *data, bool ok, unsigned before, unsigned after)
{
	if (auto *slot = claim(token)) {
		auto &r = slot->pending;
		r.output_attempted = true;
		r.api_success = ok;
		r.generation_known = ok && after != 0 && after - before == 1u;
		r.output = stamp<actuator_motors_s>(data, r.generation_known ? after : 0);
		slot->commit();
	}
}
