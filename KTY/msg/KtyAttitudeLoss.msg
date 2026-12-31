# Published only when the active estimator abandons an aligned attitude.
uint64 timestamp # [us] time of invalidation; NOT a command
uint64 timestamp_sample # [us] last vehicle_attitude sample of that solution

# Diagnostic only. First rejecting branch, not a root cause or a stop command.
uint64 gyro_end                 # [us] triggering IMU sample, zero if unavailable
uint64 accel_end                # [us] independent force endpoint, zero if unavailable
uint16 conditions               # facts at the rejecting branch, not later checks
uint8 reason
uint8 accel_clipping
uint8 gyro_clipping
uint8 previous_bad              # accepted bad-force windows in preceding 100ms, capped at two
uint8 consecutive_bad           # including this bad-force window, 0 if clean or unknown
uint8 UNKNOWN = 0
uint8 PACKET = 1
uint8 INPUT = 2
uint8 CONTINUITY = 3
uint8 BAD_FORCE = 4
uint8 EPOCH = 5
uint8 PROPAGATION = 6
uint16 DATA_GAP = 1
uint16 SEQUENCE_GAP = 2
uint16 ACCEL_BREAK = 4
uint16 GYRO_BREAK = 8
uint16 EXHAUSTED = 16
uint16 EXPIRED = 32
uint16 CALIBRATION = 64
uint16 TIME_GAP = 128
uint16 JOINED = 256
uint16 REJECTED_TAIL = 512
uint16 RESELECT = 1024
uint16 QUEUE_GAP = 2048
