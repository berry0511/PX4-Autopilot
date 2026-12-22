# KTY control — PX4 4001

Not flight qualified. Do not use previous test procedures to arm hardware.
Use the KTY board overlays and [startup instructions](../../../ROMFS/kty_common/README.md).
The startup scripts invoke `kty_control start` only after the estimator, native
land detector and PX4 control allocator have started.

All four targets build KtyControl.cpp. The estimator supplies KtyControlHistory;
only the last current tuple may actuate. PilotModes selects guidance from
Commander (Stabilized, Altitude, Position, Takeoff, Hold or Land), never from
the build label. Both pilot and automatic commands share MotorSession, ImuGrid,
one QuadRateLoop, MAX state reporting and NativeAllocation. Do not use an
automatic-only flight to qualify the manual input path.
H743-v2 uses the receiver and Commander.
The original 4001 board wiring requirement remains: DShot, nonreversible,
CH1..4 functions 103,102,104,101. The radio must be SBUS or CRSF.
Manual input follows COM_RC_LOSS_T, separate from live receiver health.
SITL supports native Gazebo X500 auto takeoff, hold and normal AUTO_LAND.
For all KTY targets the Commander takeoff event/time follows the first valid MAX
airborne observation after arming (sample age at most 50 ms). Loss of contact
in PX4 is not a physical lift timestamp. PX4 still owns the land detector,
home position capture, auto-disarm interlock and disarming. Before MAX lift,
ordinary LAND and HOLD requests during armed takeoff are rejected as mode
changes and cancel the ramp for this arming epoch. The native mode remains
TAKEOFF during the abort, not a fabricated LAND or HOLD. Ground idle is not
disarm. The cancellation notification is not a flight or motor command:
TakeoffStatus reports a phase and ActionRequest has no per-arm abort action.
In flight DirectLand brakes and commands descent.
Failsafe modes and repeated takeoffs in one process are not qualified.

Timing.hpp derives numerical steps, filters and control spacing from each build.
Gazebo SITL/HITL: 250 Hz IMU and control (4 ms). H743 native/SIH: 800 Hz observer grid
(1.25 ms), 400 Hz control. Physical board rates must be measured separately.
KTY publishes vehicle_thrust_setpoint then vehicle_torque_setpoint in FRD.
PX4 control_allocator alone generates actuator_motors. The stock mixer, DShot
and Gazebo ESC retain PX4 arming, test, idle, timeout and failsafe behavior.
A zero setpoint is not disarming. Do not assume loss of a setpoint stops
motors. A rejected gyro interval cannot drive motors. A pending neutral RC edge
is not an output grant: recheck the fresh pilot sample and all interlocks.
After actual drive, revocation cannot automatically re-enter within that arm.
The controller has a 10 ms output watchdog, not a separate mixer override.
For KTY simulated board outputs the normalized range includes idle: stop=0,
idle=0.15, maximum=1. HITL requires the matching v2 bridge. Ordinary zero
thrust while armed is not a physical disarm. SIH and real motors are not
expected to share a particular physical RPM.

NativeAllocation projects matching motor samples with PX4 rotor geometry and
normalized effectiveness. This is modeled allocated control, not measured thrust.
Inputs without a new completed sample retain the last applied estimate.
The old QuadAllocation solve and shadow mapping are host reference tests only,
not proof of PX4 control authority or flight performance. See HISTORICAL.md
for pre-migration research, not operating instructions.

A controller tick stores one command (sample ID, three torques, collective).
An observer-only tick never replaces a pending command. Stop and reset discard it.
For delayed allocation, retain the four most recently published sample IDs
in a fixed PX4 timestamp buffer. Accept exact, strictly advancing replies
older than the observer tick, once per session. This is not an output watchdog.
The projection still reflects the latest received motor sample, not a
guarantee that every publication was delivered. See test/native_allocation.cpp
for host-side batch, delay and geometry checks.
