uint64 timestamp	# time since system start (microseconds)

uint64 authorization_timestamp # last motor authorization edge (us); unchanged on status refresh
uint64 armed_time       # current arming epoch; zero when disarmed

bool armed		# Set to true if system is armed
bool prearmed		# Set to true if the actuator safety is disabled but motors are not armed
bool ready_to_arm	# Set to true if system is ready to be armed
bool lockdown		# Set to true if actuators are forced to being disabled (due to emergency or HIL)
bool kill               # Set to true if manual throttle kill switch is engaged
bool termination        # Send out failsafe (by default same as disarmed) output
bool in_esc_calibration_mode # IO/FMU should ignore messages from the actuator controls topics
bool force_motor_stop # Force motor functions only to disarmed outputs, including during termination
