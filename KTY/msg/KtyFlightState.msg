# Internal flight state, not a landing or arming decision.
uint64 timestamp # [us] publication time
uint64 timestamp_sample # [us] IMU allocation sample, zero invalidates
uint64 observer_sample # [us] recent disarmed MAX observation, never authorizes a motor
bool airborne # post-allocation flight detector
bool landing_idle # KTY allocation restricted to idle for this arm, not physical motor status
