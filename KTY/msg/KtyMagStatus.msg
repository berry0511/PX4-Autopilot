# Sampled role diagnostics, not a control input
uint64 timestamp
uint64 last_heading_aid
uint64[3] timestamp_sample
uint64[3] score_timestamp_sample # measurement underlying last score; zero if unavailable
uint32[3] requested_id
uint32[3] device_id
float32[3] field_ga
float32[3] tracked_ga
float32[3] score
float32[3] spread_deg_s # angular rate envelope used in scoring, before factor 5
float32[3] strength_rate_ga_s # signed strength derivative before factor 20
int8 seed_slot # initial role, not necessarily still selected
float32 health
int8 selected
bool heading_aided
bool xy_valid
uint8[3] calibration_count
uint8[3] reason
uint8 SELECTED = 0
uint8 BLOCKED = 1
uint8 MISSING = 2
uint8 INITIALIZING = 3
uint8 LOW_SCORE = 4
uint8 ALTERNATE = 5
uint8 STALE = 6
bool model_valid # usable model, not proof of magnetic health or completed alignment
float32 declination_deg # WMM, east positive, NaN without accepted fix
float32 applied_declination_deg # actual geographic correction
float32 expected_dip_deg # positive down
float32 expected_ga
float32[3] dip_deg # tracked measurement, NaN when unavailable
float32 motion_ned_deg # cumulative east-positive dynamic correction, separate from WMM
float32 motion_residual_rad # ENU residual; zero when not weighted
float32 motion_weight
float32 imu_jerk_xy # cm/s^3
float32 pvt_jerk_xy # cm/s^3
uint32 motion_updates # qualified steps since estimator startup
uint64 last_motion_sample # most recent qualified IMU time, not an aid validity flag
