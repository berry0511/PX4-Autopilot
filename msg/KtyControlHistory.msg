# SITL x500 and H743 bench. Synchronous historical inputs, never an actuator request.
uint64 timestamp # [us] estimator processing time
uint64 accel_end # [us] independent calibrated acceleration endpoint, H743 bench
VehicleImu imu
VehicleAttitude attitude
VehicleLocalPosition local
uint8 ORB_QUEUE_LENGTH = 4
