# Synchronous historical inputs, never an actuator request.
uint64 timestamp # [us] estimator processing time
uint64 accel_end # [us] calibrated acceleration endpoint
bool historical # never actuate from a catch-up frame
VehicleImu imu
VehicleAttitude attitude
VehicleLocalPosition local
uint8 ORB_QUEUE_LENGTH = 4
