# Up-positive cumulative diagnostics only; subtract only within one epoch.
uint64 timestamp
uint64 timestamp_sample
uint64 epoch # first prediction sample after reset
uint64 baro_sample
uint64 pvt_receipt
uint32 steps
uint32 corrections
uint32 source_changes
float32 dt_gyro_s # summed time
float32 dt_accel_s
float32 position_m
float32 velocity_m_s
float32 predicted_m # includes prediction-side clears before Z acquisition
float32 predicted_m_s
float32 feedback_m # includes capture and reference shifts
float32 feedback_m_s
float32[3] bias_flu_m_s2
int8 source # selected MAX index; -1 if no current qualified output
bool corrected
bool captured
uint32 captures # cumulative within prediction epoch
uint32 baro_resets
int8 primary # raw vertical primary before published validity checks

# Standard PVT lever pairing, last attempt and cumulative counts in this prediction epoch.
uint64 pair_receipt
uint64 pair_latest
uint64 pair_alignment
uint64 pair_gyro
uint32 pvt_gaps
uint32 pair_recoveries
uint32 pair_rejects
uint32 pvt_unavailable
uint32 xy_uncorrected
int8 xy_primary
uint64 pvt_history
uint64 baro_history
float32 pvt_position_z # observer error, m
float32 pvt_velocity_z # observer error, m/s
uint32 pair_late_rejects # receipt before last tick, no eligible prior alignment
