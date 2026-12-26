# Sampled after a successful KTY pilot command. Diagnostics only.
uint64 timestamp
uint64 timestamp_sample # paired IMU evidence
uint64 stick_sample
float32 roll
float32 pitch
float32 yaw_enu_rad # from East towards North
float32[2] velocity_enu # XY controller output m/s, NaN outside Position
float32[2] wind_enu # disturbance m/s^2
float32[2] tilt_flu # tracker input roll, pitch rad (positive pitch nose down)
uint8 mode # KTY 0 stabilized 1 altitude 2 position
bool heading_aided
uint32 wind_gap_resets # cumulative since controller start; not disarm or mode resets
uint32 wind_joined_pairs # exact two-packet observer drains, newest force only
