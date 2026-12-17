# Buffered copy for the single-IMU x500 STOP probe only.
uint64 timestamp # [us] original publication time
VehicleImu imu
uint32 sequence # producer attempts, modulo 2^32
uint8 ORB_QUEUE_LENGTH = 16
