# KTY: a distinct allocation, observed after actual motor publication.
uint64 timestamp # [us] original motor publication, never the reader's time
uint64 timestamp_sample # [us] original observation, zero for inactive commands
uint64 request # [us] KTY command publication
uint64 observer_sample # [us] observer paired with standby command, if available
uint64 allocator # applied library instance
uint64 revision # applied configuration epoch
uint64 full_sample # [us] last unmasked complete flight sample on the same layout
uint16 stop_mask # exact single motor explicitly stopped, zero for normal receipts
uint32 motor_generation # uORB generation of the verified output
uint8 motor_count # allocation columns confirmed against the motor group
bool at_rest # inactive request produced zero commands (not measured RPM)
