# H743 TIM1 passive observation, not an actuation receipt or ESC clock
uint64 timestamp
uint64 tx_us
uint64 selected_us
uint64 capture_begin_us
uint64 capture_enabled_us
uint64 decoded_us
uint32 epoch
uint32 tx_sequence
uint32 poll_sequence
uint32 rpm_sequence # per output, zero unless fresh native KTY eRPM evidence
uint32 skipped # cumulative missing ring records, excludes intentional idle thinning
uint32 publish_errors
uint16[4] code # raw packet >> 5 in physical order, 48..2047 for drive
uint16 payload
int32 value # raw decoder value, eRPM / 100 for speed
float32 apparent_tau_ms # isolated step only, NaN otherwise, never used for control
float32 apparent_delay_ms # host TX to decode timebase, NOT a pure motor delay
uint8 output # zero based
uint8 motor # one based, zero if unmatched
uint8 result # kty_bdshot_result
uint8 bits
uint8 dma_status
uint8 packet_type
bool paired # same epoch, TX, timer, DMA start and mapping
bool drive # four normal throttle packets
bool rising # valid only with finite apparent_tau_ms
uint8 ORB_QUEUE_LENGTH = 16
