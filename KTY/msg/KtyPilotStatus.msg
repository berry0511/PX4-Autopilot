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

# Matched to the committed candidate. FLU yaw is positive left; stick positive right.
uint64 yaw_feedback_time        # [us] prior allocator completion, 0 when unavailable
float32 yaw_stick               # normalized pilot input before mode deadband
float32 yaw_target_rate         # [rad/s] tracker output
float32 yaw_target_accel        # [rad/s^2] tracker output
float32 yaw_rate_estimate       # [rad/s] rate ESO
float32 yaw_disturbance         # [rad/s^2] filtered ESO disturbance
float32 yaw_effectiveness       # effective gain including slope, environment and response
float32 yaw_request             # differential request, internal units before allocation
float32 yaw_feedback            # previous allocated differential, NaN if missing, not measured thrust
float32 prediction_tau # seconds, R/P/Y/Z ESO prediction actually selected for this tick
