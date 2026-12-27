#pragma once

#include <stdint.h>
#ifdef __PX4_NUTTX
#include <px4_platform_common/micro_hal.h>
#else
#include <pthread.h>
#endif

namespace kty
{
// One FunctionMotors per motor mixer. A full, unambiguous group is
// necessary for learning, NOT for output. Never merge split providers.
class CurveReceipt
{
public:
	struct Record {
		uint64_t sample{}, published{}, returned{}, owner{}, mapping{}, sequence{};
		unsigned generation{}, mask{};
		float factor{};
		bool success{}, usable{};
	};

	CurveReceipt()
	{
		Guard lock;
		auto &s = state();
		_owner = ++s.epoch;
		++s.users;
		++s.sequence;
		s.latest = {};
	}

	~CurveReceipt()
	{
		Guard lock;
		auto &s = state();
		++s.epoch;
		--s.users;
		++s.sequence;
		s.latest = {};
	}

	CurveReceipt(const CurveReceipt &) = delete;
	CurveReceipt &operator=(const CurveReceipt &) = delete;

	void begin(uint64_t sample, uint64_t published, unsigned generation, float factor)
	{
		_input = {};
		_input.sample = sample;
		_input.published = published;
		_input.generation = generation;
		_input.factor = factor;
		_input.owner = _owner;
		Guard lock;
		auto &s = state();
		s.latest = {};
		_input.sequence = ++s.sequence;
		_epoch = s.users == 1 ? s.epoch : 0;
	}

	void finish(bool fresh, uint64_t mapping, unsigned mask, bool usable, bool success, uint64_t now)
	{
		Guard lock;
		auto &s = state();

		if (!_epoch || _epoch != s.epoch || s.users != 1) { return; }

		if (!fresh) {
			// A cached callback cannot certify a failed or missed conversion.
			if (!usable || mapping != s.latest.mapping || !success) {
				++s.sequence;
				s.latest = {};
			}

			return;
		}

		s.latest = _input;
		s.latest.mapping = mapping;
		s.latest.mask = mask;
		s.latest.usable = usable;
		s.latest.success = success;
		s.latest.returned = now;
	}

	static Record read()
	{
		Guard lock;
		return state().latest;
	}

private:
	// Same short flat-image guard as MotorDeadline, independent storage.
	// Never call a driver, uORB, clock or allocator while holding it.
	struct Guard {
#ifdef __PX4_NUTTX
		irqstate_t flags{px4_enter_critical_section()};
		~Guard() { px4_leave_critical_section(flags); }
#else
		static pthread_mutex_t &mutex()
		{
			static pthread_mutex_t lock = PTHREAD_MUTEX_INITIALIZER;
			return lock;
		}
		Guard() { pthread_mutex_lock(&mutex()); }
		~Guard() { pthread_mutex_unlock(&mutex()); }
#endif
	};

	struct Shared {
		Record latest;
		uint64_t epoch, sequence;
		unsigned users;
	};

	static Shared &state()
	{
		static Shared shared{};
		return shared;
	}

	uint64_t _owner{}, _epoch{};
	Record _input{};
};
}
