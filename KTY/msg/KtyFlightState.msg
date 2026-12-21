# MAX 4X numerical state, SITL STOP and FLIGHT. Never a landing or arming decision.
uint64 timestamp # [us] publication time
uint64 timestamp_sample # [us] IMU allocation sample, zero invalidates
bool airborne # post-allocation flight detector
