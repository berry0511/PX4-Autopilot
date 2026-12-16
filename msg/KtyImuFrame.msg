# Shadow-only inertial increments in FRD. Never a navigation solution.
uint64 timestamp
uint64 timestamp_sample
uint64 timestamp_accel
uint32 gyro_device_id
uint32 accel_device_id
uint32 gyro_dt_us
uint32 accel_dt_us
uint32 missed
uint32 rejected
uint32 epoch # First accepted frame after discontinuity starts a new epoch
float32[3] delta_angle # rad
float32[3] delta_velocity # m/s specific-force integral, not navigation velocity
float32[4] relative_q # wxyz since epoch start, gyro only; no absolute attitude or yaw alignment
