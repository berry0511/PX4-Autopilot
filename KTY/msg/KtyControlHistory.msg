# A coherent estimator snapshot. The IMU integrals are metadata for continuity, never replayed.
uint64 epoch # [us] estimator reset epoch
float32[3] rate_frd # [rad/s] calibrated angular rate averaged over the gyro window
float32 up_acceleration # [m/s^2] gravity-compensated, averaged over the accelerometer window
uint64 timestamp # [us] estimator processing time
uint64 accel_end # [us] calibrated acceleration endpoint
uint64 clip_gyro_start # [us] previous good endpoint before bounded acceleration quarantine, otherwise zero
uint64 clip_accel_start # [us] corresponding independent acceleration endpoint
uint64 impact_cut # [us] end of quarantined interval only on a confirmed vertical speed repair
bool historical # never actuate from a catch-up frame
float32 motion_enu_rad # concurrent dynamic alignment, not a body rotation
VehicleImu imu
VehicleAttitude attitude
VehicleLocalPosition local
uint8 ORB_QUEUE_LENGTH = 4
