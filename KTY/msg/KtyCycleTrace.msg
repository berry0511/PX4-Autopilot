# Diagnostic H743 only. Four scheduled slots; HRT us. Never a motor receipt.
uint64 timestamp # low-priority drain time
uint64 segment # first scheduled tick after module start
uint64[4] tick
uint64[4] arm
uint64[4] gyro_end
uint64[4] accel_end
uint64[4] pilot_time
uint64[4] entered
uint64[4] sent # setpoint stamp, successful pair only
uint64[4] owner # allocation model tick
uint64[4] completed # allocator publication, not ESC time
uint64[4] finish # after output handling
uint32 first # first scheduled slot, modulo 2^32
uint32 lost # cumulative producer drops in slots
uint32 errors # prior uORB publication failures in packets
uint32[4] generation
uint32[4] clears # cumulative controller withdrawals from drive
uint16[4] flags
uint8[4] result # CycleTrace::Result, independent of periodic()
uint8 count # valid leading slots; 0..3 marks normal controller exit
uint8[3] reserved
uint8[4] status # periodic return code
uint8[4] mode
uint8[4] guidance
uint8[4] nav
uint8[4] z_cmd
uint8[4] z_next
uint8[4] yaw_next
# Up cm, s, percent; FLU rad, s. See CycleTrace.hpp for validity.
float32[4] stick_z
float32[4] stick_yaw
float32[4] up
float32[4] vz
float32[4] az
float32[4] tilt_cos
float32[4] ref_z
float32[4] ref_v
float32[4] ref_a
float32[4] goal_v
float32[4] goal_a
float32[4] boost
float32[4] jerk
float32[4] error
float32[4] z_throttle
float32[4] gain
float32[4] eso_a
float32[4] drive
float32[4] force
float32[4] tau
float32[4] gyro
float32[4] yaw
float32[4] rate
float32[4] disturbance
float32[4] filtered
float32[4] power
float32[4] goal_rate
float32[4] goal_accel
float32[4] effectiveness
float32[4] request
float32[4] throttle
float32[4] fb_z
float32[4] fb_yaw
float32[4] sent_z
float32[4] sent_yaw
uint8 ORB_QUEUE_LENGTH = 8
