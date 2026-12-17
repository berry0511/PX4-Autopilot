# SITL x500 STOP only. Exact inputs to a live shadow allocation after successful stop-marker publication.
uint64 timestamp # [us] receipt time
uint64 marker_timestamp # [us] timestamp of the all-NaN motor marker
# Diagnostic snapshots of sensor_gps instance 0 around marker publication, NOT control inputs.
uint64[2] gps_timestamp # [us] before, after; zero when unavailable
uint32[2] gps_generation # associated uORB generations
uint32 sequence # starts at 1 per controller instance, includes failed receipt writes
VehicleImu imu
VehicleAttitude attitude
VehicleLocalPosition local
uint8 ORB_QUEUE_LENGTH = 16
