# Provenance only: an explicit, accepted user HOLD became the actual mode.
# No consumer may use this as a mode request or motor authorization.
uint64 timestamp # [us] exact resulting vehicle_status.nav_state_timestamp
uint64 armed_time # [us] associated arm epoch
uint64 previous_timestamp # [us] preceding TAKEOFF or LAND nav_state_timestamp
