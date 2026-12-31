#pragma once

#include <stdint.h>

// KTY/H7 diagnostics only. Raw trace for stopped-image snapshots, not a
// concurrent API. Read only committed slots; never infer delivery or use
// these timestamps as the ESC's own measurement clock.
#define KTY_DSHOT_DEPTH 8
#define KTY_DSHOT_OUTPUTS 10
#define KTY_DSHOT_TIMERS 5

enum kty_dshot_state {
	KTY_DSHOT_UNUSED, KTY_DSHOT_NOT_READY, KTY_DSHOT_UNINITIALIZED,
	KTY_DSHOT_BUSY, KTY_DSHOT_NO_DMA, KTY_DSHOT_STARTED, KTY_DSHOT_STARTED_RX
};

enum kty_bdshot_result {
	KTY_BDSHOT_PENDING, KTY_BDSHOT_NO_CHANNEL, KTY_BDSHOT_NO_DMA,
	KTY_BDSHOT_BAD_CRC, KTY_BDSHOT_DECODED
};

struct kty_dshot_lane {
	float input;
	uint16_t rounded;
	uint16_t packet; // final 16 bits, including telemetry and checksum
	int8_t motor; // zero based, -1 for no motor
	uint8_t timer;
	uint8_t assigned;
	uint8_t packed;
	uint8_t scaled_3d; // conversion path, even if the resulting code coincides
};

struct kty_dshot_timer {
	uint64_t start_us; // immediately before the DMA start path
	uint64_t request_us; // after enabling the DMA update request
	uint8_t state;
};

struct kty_dshot_tx {
	uint64_t begin_us;
	uint64_t end_us;
	uint32_t sequence;
	uint32_t epoch;
	uint32_t requested;
	uint32_t bidirectional;
	int32_t initialized;
	uint16_t blocked_by; // one-based busy timer; zero if no busy return
	uint8_t commands;
	uint8_t committed;
	struct kty_dshot_lane lane[KTY_DSHOT_OUTPUTS];
	struct kty_dshot_timer timer[KTY_DSHOT_TIMERS];
};

struct kty_bdshot_rx {
	uint64_t tx_us;
	uint64_t selected_us;
	uint64_t capture_begin_us; // before capture DMA start
	uint64_t capture_enabled_us; // after enabling the timer
	uint64_t decoded_us; // end of observation, including failed attempts
	uint32_t sequence; // per timer, not an output sequence
	uint32_t epoch;
	uint32_t tx_sequence;
	uint32_t rpm_sequence; // per output; zero if no qualified new eRPM
	int32_t value; // unscaled native decoder units
	uint8_t output;
	uint8_t type; // valid only for DECODED
	uint8_t dma_status;
	uint16_t payload; // 12-bit native payload when decoded
	uint8_t bits; // before decoder padding/trimming; 0 if no usable intervals
	uint8_t result;
	uint8_t committed;
};

struct kty_dshot_trace {
	uint32_t epoch;
	uint32_t requested;
	uint32_t bidirectional;
	int32_t initialized;
	uint32_t calls;
	uint32_t polls[KTY_DSHOT_TIMERS];
	uint32_t rpm[KTY_DSHOT_OUTPUTS];
	struct kty_dshot_tx tx[KTY_DSHOT_DEPTH];
	struct kty_bdshot_rx rx[KTY_DSHOT_TIMERS][KTY_DSHOT_DEPTH];
};

#ifdef __cplusplus
extern "C" {
#endif
extern volatile struct kty_dshot_trace kty_dshot_trace;
uint32_t kty_dshot_begin(int ready);
// Synchronous TX owner only, between begin/end. Zero means no learning evidence.
uint64_t kty_dshot_learning_map(uint32_t epoch, uint32_t sequence);
void kty_dshot_map(unsigned index, int motor, float input, uint16_t rounded);
void kty_dshot_scaled_3d(unsigned index);
void kty_dshot_commands(void);
void kty_dshot_end(void);
#ifdef __cplusplus
}
#endif
