# Calibrated PX4 intervals: gyro end in imu.timestamp_sample, accel end below.
uint64 timestamp # [us] original publication time
uint64 accel_end # [us] accelerometer integration endpoint
bool data_gap # raw uORB generation loss in this integral
VehicleImu imu
uint32 sequence # producer attempts, modulo 2^32
uint8 ORB_QUEUE_LENGTH = 16
