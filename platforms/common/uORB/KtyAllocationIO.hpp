#pragma once

#include <stdint.h>
#include <stddef.h>

namespace uORB
{

// Latest diagnostic state of a primary torque poll. Not proof of calculation,
// acceptance, freshness or delivery. A reader can skip intermediate events.
struct KtyAllocationIO {
	struct Stamp {
		uint64_t timestamp;
		uint64_t sample;
		unsigned generation;
	};

	uint64_t sequence; // per slot, across owner lifetimes
	uint64_t instance; // pair with slot
	uint64_t cycle;
	Stamp torque;
	Stamp thrust_input;
	Stamp output;
	bool active;
	bool torque_read;
	bool thrust_attempted;
	bool thrust_read;
	bool thrust_advanced;
	bool output_attempted;
	bool api_success;
	bool generation_known;

	static constexpr unsigned capacity = 2;
	// With output_only, retain the last attempt (including failure or
	// timer republish) across an unfinished poll. Still not a queue.
	static bool readAfter(unsigned slot, uint64_t previous, KtyAllocationIO &out, bool output_only = false);
	static unsigned untracked();

private:
	friend class SubscriptionCallbackWorkItem;
	template<bool> friend class SubscriptionIntervalBase;
	friend class Subscription;
	friend class PublicationBase;
	static void bind(const void *owner, size_t size, const void *callback);
	static void unbind(const void *callback);
	static void poll(unsigned token, const void *data, unsigned generation);
	static void thrust(unsigned token, const void *data, unsigned generation, bool advanced);
	static unsigned ticket(const void *endpoint, bool callback = false);
	static void motors(unsigned token, const void *data, bool ok, unsigned before, unsigned after);
};

} // namespace uORB
