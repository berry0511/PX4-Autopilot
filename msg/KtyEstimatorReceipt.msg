# Native x500 SITL STOP diagnostic only. New inputs, not necessarily accepted fixes.
uint64 timestamp # [us] processing time after input reads
uint64 timestamp_sample # [us] consuming IMU sample
uint64 epoch # [us] IMU restart sample
uint64 gps_timestamp # [us] sensor_gps publication or zero when not read
uint64 gps_read # [us] clock used for GPS validation
uint64 mag_timestamp # [us] vehicle_magnetometer publication or zero when not read
uint64 mag_sample # [us] magnetic measurement time
uint32 sequence # receipt attempts since module start
uint32 imu_sequence # corresponding KtyImu sequence
uint32 mag_device_id
float32[3] magnetometer_ga
uint8 mag_calibration_count
uint8 ORB_QUEUE_LENGTH = 16
