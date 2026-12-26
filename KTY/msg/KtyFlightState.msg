# Internal flight state, not a landing or arming decision.
uint64 timestamp # [us] publication time
uint64 timestamp_sample # [us] IMU allocation sample, zero invalidates
uint64 observer_sample # [us] recent standby MAX observation, never authorizes a motor
uint64 lift_time # [us] sample of current confirmed MAX lift; reporting and statistics only
bool airborne # post-allocation flight detector
bool landing_idle # KTY allocation currently restricted to idle, not physical motor status
bool lift_confirmed # current MAX lift edge, display only; invalidated by landing or idle capture
