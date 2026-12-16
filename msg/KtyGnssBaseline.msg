# Diagnostic UBX observation, NOT a heading or fix validity decision.
# Frozen RELPOSNED/PVT pair. Subsequent PVT heartbeats change only latest_pvt_timestamp.
uint64 timestamp           # [us] local receipt of RELPOSNED or session end
uint64 receiver_epoch      # [us] local driver session start; changes on reset or reconfiguration
uint64 latest_pvt_timestamp # [us] newest PVT receipt in session, not the fix paired with REL
uint64 pvt_timestamp       # [us] local PVT receipt, zero until seen in this session
uint32 device_id           # match by device and epoch, not uORB instance
uint32 pvt_itow_ms         # [ms] GPS time of week, not UTC
uint32 relative_itow_ms    # [ms] GPS time of week, not UTC
int32[3] position_cm       # [cm] NED integer fields before HP addition
uint32[2] accuracy_ne      # [0.1 mm] UBX accN and accE
uint32 relative_flags      # raw RELPOSNED flags
uint16 reference_station_id
uint8 pvt_fix_type         # raw NAV-PVT fixType
uint8 pvt_flags            # raw NAV-PVT flags
uint8 relative_version
bool has_relative          # false explicitly invalidates the session
