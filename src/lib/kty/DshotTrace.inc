// Included once by the STM32 DShot backend. One driver work item writes
// the TX ring. Each timer owns its RX ring until cycle_complete. Keep the
// outstanding identity outside the TX ring: busy calls can wrap the ring.
#include <lib/kty/DshotTrace.h>

_Static_assert(MAX_TIMER_IO_CHANNELS <= KTY_DSHOT_OUTPUTS, "KTY DShot lane capacity");
_Static_assert(MAX_IO_TIMERS <= KTY_DSHOT_TIMERS, "KTY DShot timer capacity");

volatile struct kty_dshot_trace kty_dshot_trace;
static volatile struct kty_dshot_tx *kty_tx;
static struct {
	uint64_t start_us;
	uint32_t epoch;
	uint32_t sequence;
	bool awaiting;
} volatile kty_outstanding[KTY_DSHOT_TIMERS];

static uint32_t kty_next(uint32_t previous)
{
	return previous == UINT32_MAX ? 1 : previous + 1;
}

void kty_dshot_begin(int ready)
{
	volatile struct kty_dshot_trace *t = &kty_dshot_trace;
	const uint32_t sequence = kty_next(t->calls);
	t->calls = sequence;
	kty_tx = &t->tx[sequence % KTY_DSHOT_DEPTH];
	kty_tx->committed = 0;
	kty_tx->begin_us = hrt_absolute_time();
	kty_tx->sequence = sequence;
	kty_tx->epoch = t->epoch;
	kty_tx->requested = t->requested;
	kty_tx->bidirectional = t->bidirectional;
	kty_tx->initialized = t->initialized;
	kty_tx->blocked_by = 0;
	kty_tx->commands = 0;

	for (unsigned i = 0; i < MAX_TIMER_IO_CHANNELS; ++i) {
		// Payload fields are valid only under their corresponding flag.
		kty_tx->lane[i].assigned = 0;
		kty_tx->lane[i].packed = 0;
		kty_tx->lane[i].scaled_3d = 0;
	}

	for (unsigned i = 0; i < MAX_IO_TIMERS; ++i) {
		kty_tx->timer[i].start_us = 0;
		kty_tx->timer[i].request_us = 0;
		kty_tx->timer[i].state = ready ? KTY_DSHOT_UNUSED : KTY_DSHOT_NOT_READY;
	}
}

void kty_dshot_map(unsigned index, int motor, float input, uint16_t rounded)
{
	if (index < MAX_TIMER_IO_CHANNELS) {
		volatile struct kty_dshot_lane *lane = &kty_tx->lane[index];
		lane->motor = motor;
		lane->input = input;
		lane->rounded = rounded;
		lane->assigned = 1;
	}
}

void kty_dshot_scaled_3d(unsigned index)
{
	if (kty_tx && index < MAX_TIMER_IO_CHANNELS) {
		kty_tx->lane[index].scaled_3d = 1;
	}
}

void kty_dshot_commands(void)
{
	kty_tx->commands = 1;
}

void kty_dshot_end(void)
{
	kty_tx->end_us = hrt_absolute_time();
	kty_tx->committed = 1;
	kty_tx = NULL;
}

static void kty_dshot_start(uint8_t timer, bool capture)
{
	if (!kty_tx) { return; }

	const uint64_t now = hrt_absolute_time();
	kty_tx->timer[timer].start_us = now;
	kty_tx->timer[timer].state = capture ? KTY_DSHOT_STARTED_RX : KTY_DSHOT_STARTED;

	if (capture) {
		kty_outstanding[timer].epoch = kty_tx->epoch;
		kty_outstanding[timer].sequence = kty_tx->sequence;
		kty_outstanding[timer].start_us = now;
		kty_outstanding[timer].awaiting = true;
	}
}

static volatile struct kty_bdshot_rx *kty_rx_slot(uint8_t timer)
{
	return &kty_dshot_trace.rx[timer][kty_dshot_trace.polls[timer] % KTY_DSHOT_DEPTH];
}

static void kty_bdshot_select(uint8_t timer, uint8_t channel, uint8_t status)
{
	kty_dshot_trace.polls[timer] = kty_next(kty_dshot_trace.polls[timer]);
	volatile struct kty_bdshot_rx *r = kty_rx_slot(timer);
	r->committed = 0;
	r->sequence = kty_dshot_trace.polls[timer];
	r->epoch = kty_outstanding[timer].epoch;
	r->tx_sequence = kty_outstanding[timer].awaiting ? kty_outstanding[timer].sequence : 0;
	kty_outstanding[timer].awaiting = false;
	r->capture_begin_us = 0;
	r->capture_enabled_us = 0;
	r->bits = 0;
	r->payload = 0;
	r->tx_us = kty_outstanding[timer].start_us;
	r->selected_us = hrt_absolute_time();
	r->output = output_channel_from_timer_channel(timer, channel);
	r->dma_status = status;
	r->rpm_sequence = 0;
	r->result = KTY_BDSHOT_PENDING;
	r->type = UINT8_MAX;
	r->value = 0;
}

static void kty_bdshot_result(uint8_t timer, uint8_t result, const struct BDShotTelemetry *packet, uint64_t now)
{
	volatile struct kty_bdshot_rx *r = kty_rx_slot(timer);
	if (r->committed || !r->sequence) { return; }

	r->decoded_us = now;
	r->result = result;

	if (packet) {
		r->type = packet->type;
		r->value = packet->value;
		const uint8_t out = r->output;

		// Native reads and counters are independent. Conservatively omit
		// ambiguous EDT type zero, empty periods and failed DMA transfers.
		if (out < MAX_TIMER_IO_CHANNELS && packet->type == DSHOT_EDT_ERPM
		    && r->tx_sequence && r->epoch == kty_dshot_trace.epoch
		    && (r->dma_status & DMA_STATUS_TCIF)
		    // On H7 DMA_STATUS_ERROR omits FIFO errors. Only TC with optional HT is unambiguous.
		    && !(r->dma_status & ~DMA_STATUS_SUCCESS)
		    && r->tx_us <= r->selected_us && r->selected_us <= r->capture_begin_us
		    && r->capture_begin_us && r->capture_begin_us <= r->capture_enabled_us
		    && r->capture_enabled_us <= now && r->bits >= 18 && r->bits <= 24
		    && (r->payload & 0x1ff) && (!_edt_enabled || (r->payload & 0x100))) {
			const uint32_t seq = kty_next(kty_dshot_trace.rpm[out]);
			kty_dshot_trace.rpm[out] = seq;
			r->rpm_sequence = seq;
		}
	}

	r->committed = 1;
}
