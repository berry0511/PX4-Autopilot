# kty_n10 single-antenna PVT. Rejected fixes carry zero fix_type and flags.
uint64 timestamp           # [us] local receipt or session end
uint64 receiver_epoch      # [us] driver session start, match together with device_id
uint32 device_id
uint32 itow_ms             # [ms] GPS time of week
int32 latitude_e7          # [1e-7 deg]
int32 longitude_e7         # [1e-7 deg]
int32 altitude_msl_mm      # [mm]
int32[3] velocity_ned_mm_s # [mm/s] north, east, down
uint32 h_acc_mm            # [mm]
uint32 v_acc_mm            # [mm]
uint32 s_acc_mm_s          # [mm/s]
uint16 pdop_raw         # AC62 PVT offset 76, 65535 if unavailable; ignore when !has_pvt
uint8 fix_type
uint8 flags
uint8 num_sv
bool has_pvt               # false on session end; true does not imply a valid fix

uint8 ORB_QUEUE_LENGTH = 4
