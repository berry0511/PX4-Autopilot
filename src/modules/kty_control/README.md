# KTY control reference kernels

**H743-v2 can spin real motors. Propellers OFF. Not flight qualified.**
KtyBench publishes actuator_motors and vehicle_thrust_setpoint. Commander
retains arming and hardware safety authority; the independent unarmed PX4
actuator test is unchanged. Stabilized, Altitude and Position share one
RC session, timing grid, MAX inner loops, motor allocator and publisher.
Stabilized is direct throttle (center is NOT safe idle). Altitude/Position
use a centered vertical-speed stick: neutral on ground is equal motor idle,
not STOP. Require neutral before arming and again on a fresh armed sample;
on ground recheck neutral after changing modes. Ground launch uses the MAX
20 percentage-point/s ramp on positive stick: do not hold the stick high
on a bench or a restrained aircraft. In flight center brakes and holds Z.
Position adds body-relative horizontal velocity, braking and hold.
A centered in-flight Position entry starts the MAX XY brake using the
entry velocity. After the velocity ramp and the one-second settling
counter the horizontal controller captures its own projected point;
subsequent neutral requests never rewrite it with the switch position.
For Altitude -> Position only, bins missing XY from before the accepted
entry tuple advance the prior mode without a new allocation. An exact
sample uses its own navigation fields; interpolation still requires
both endpoints. No fallback for a current loss of positioning.
After a climb/descent command, release starts Z braking at the first
400 Hz control update. Only the repeated ZLock request runs at the MAX
M32 rate (50 Hz); tracking continues in between. The 800 Hz observer
and the input freshness checks do not run at the pilot-request rate.
For Altitude/Position the MAX neutral band (50 +/- 5 on 0..100)
maps to +/-0.1 on the normalized receiver. Subtract it on roll, pitch
and climb; lock yaw inside it. Retain the existing bench command scales,
not a MAX aircraft profile. Any sustained positive excursion beyond
this band can engage the ground launch ramp.
Commander owns arming. Require a disarmed, safe input and an armed
health snapshot, not a separate preflight pass one publication earlier.
A high stick while the two arm messages disagree invalidates the start.

In assisted manual modes the H743 path also reports the climb command
to the native land detector through trajectory_setpoint.velocity[2]
(NED m/s). It reflects the actual pilot intent after the neutral gate,
not the reference tracker velocity. Only successful fresh allocations
can send a finite target. Report changes and refresh on the first
allocation at or after 20 ms. Center/lock reports zero; unused axes,
Stabilized and stop use NaN. No synthetic descent for gentle stick input.
This affects native contact and automatic disarm; MAX in-air status
does not own arming. The detector latches the last command: two failed
clear attempts on exit can leave it stale. Do not assume timeout or
arbitration with external writers. Offboard is not a KTY pilot mode;
a new external owner must supply its own setpoint. Do not qualify with
a zero descent threshold, where even neutral can satisfy the comparison.

For a spring-centred throttle that should command zero climb when released,
map each desired manual height slot to Altitude (COM_FLTMODEn=1), and the
GPS-assisted slot to Position (2). Check the active slot while disarmed.
Changing a switch assignment is not a calibration or a change to Commander
fallback: Stabilized (8) remains direct thrust. The Gazebo-only STOP test
selector is not part of the H743 mixer.

BLOCKED for flight. Invalid or overdue control samples, loss of required
navigation or Commander failsafe can still revoke all motors in flight,
before a safe lower mode takes over. No automatic restart after revocation.
No implicit fallback or permission to arm. This is not a release image.

Board setup: SYS_AUTOSTART 4001, SBUS or CRSF, DShot TIM0 -4, DSHOT_MIN <= 0.055, no 3D or reverse, no duplicate functions; CH1..4 = 103,102,104,101. FR/RL CCW, FL/RR CW, nonreversible, THR_MDL_FAC=0. Same yaw
basis and logical order as x500; output functions map to pins once.
Reconfirm assignments and direction before a physical test. This symmetric
4X kernel does not identify CG or compensate unequal lever lengths.
No new tuning parameters. On the ground yaw tracking follows measurement.
Use the MAX detector with measured earth-up acceleration in Stabilized;
publish achieved collective to land_detector, not an arming decision.
Fresh complete allocations only (2500 us); 10 ms stale sample watchdog
checked when the output driver runs, not a hardware timeout guarantee.
The H743 work item may already have drained all history at a queued
wake. Recheck session and receiver interlocks without advancing control,
publishing or moving the prior timer. A new result still requires a fresh
bin. With no new data the timer targets 5 ms from the last processing
wake or the first microsecond over the 10 ms output limit, whichever
comes first; actual execution also depends on queue latency.
NaN commands STOP, zero is idle. Keep disarmed for Tools/kty/N10.md.

### H743 paired IMU path

VehicleIMU retains its native calibration, integration and coning correction.
The standard vehicle_imu timestamp_sample is the gyro endpoint only. The
existing kty_imu queue additionally carries the actual accelerometer end,
raw generation loss and producer sequence per IMU. The estimator matches
both device IDs. Magnetic field propagation and heading use gyro elapsed
time. Acceleration increments retain their independent integration periods.

PX4 Integrator accumulates raw vectors, not the overlap of two independently
timed, already calibrated integrals. BenchGrid partitions those increments by
interval overlap at 1250 us with a piecewise constant mean per source window.
It adds no sensor bandwidth. Pose is interpolated between gyro timestamps;
the current pilot command is held for the callback. The first pair anchors a
new epoch. Both clocks must be contiguous; incomplete bins are not emitted.
No extrapolation. Both input endpoints and the latest completed result must
be within 2500 us. One older fully covered bin can advance internal history
only alongside a fresh result. This is observer replay, not actuator timing.
An 800 Hz numerical count is not evidence of 800 Hz physical samples.
H743-v2 KTY only: with an 800 Hz integration request, one sample per
integrator and a gyro period over 1.05 times the accel period, VehicleIMU
also registers its PX4 accel callback. When the available accel trails by
more than half its period, wait for the nearer actual sample. No blocking
sleep, extrapolation or time shift. A new gyro, raw gap or failed callback
registration bypasses this wait. At 1499/1243 us the ideal endpoint skew
is at most 621 us rather than 1242 us. Dispatch latency still matters:
real late input or late bins must be rejected. This changes the H743
vehicle_imu publication phase as well as the KTY copy. Same-rate IMUs
do not need the extra wakeup.

For unchanged sticks, rc_update refreshes after 100 ms on the next valid
advancing RC frame, not on a timer. The original sample timestamp survives
manual source selection. KtyBench still rejects ages above 250 ms and
invalid commands. No new tuning parameters. Test: test/bench_grid.cpp.

HeadingTarget.hpp covers only the numeric portion of MAX ctrl_Position.cpp
787–807 (BodyHeadingXY_AngleLimit). No module startup, mode ownership,
timing, actuator writes or estimator subscription. Not linked into flight.
Use PX4 matrix::Dcm2 for rotation; generic stick or trajectory processing
does not implement this tracker + alignment split and limit convention.
Inputs are FLU cm/s, target tracker yaw and separate alignment in ENU
radians, speed cap in cm/s and roll/pitch limits in radians. The reference
PC_maxVelXY default is 1500; caller supplies the profile, not a new gain.
Nonpositive speed cap means uncapped here, not permission to fly.
Negative angle limits remain sentinels. Reject invalid results.
Do not add alignment to a yaw already in the aligned frame or substitute
magnetic declination, measured heading or simulator truth for tracker yaw.
Host test: compile test/heading_target.cpp with the SITL include paths
and preprocessor definitions, assertions enabled, and run it.

VerticalObserver.hpp is an isolated vertical ESO research kernel, not
linked to flight. Call reset with the observation rate, then alternate
correct (ENU vertical acceleration, gravity removed) and feedback (last
completed thrust percent, current tilt cosine), even when the slower
controller holds its command. MAX ctrl_Main.cpp:722–755 specifies 800 Hz
and a divider of 2. Do not resample 250 Hz diagnostics as 800 Hz feedback.
Reference defaults: float lag 0.07 s, bandwidth 2 (tracker pole 20),
residual cutoff 4 Hz; seed 0 or 30 according to the caller. No new knobs.
PX4 LowPassFilter2p has float coefficients and different stored states;
the MAX residual requires double input/output histories and zero reset.
Use scalar equal-pole dynamics rather than importing a three-axis module.
Output gain clipping does not clip the tracker. Invalid order, nonfinite
arithmetic or input outside the diagnostic domain invalidates the observer
until reset. These guards are KTY policy. No timing/authorization adapter,
automatic hover command, or claims of physical identification.

RateObserver.hpp: one ordinary multirotor rate axis, second-order filters,
fixed zero/one/two notch snapshot via correct(), or adaptive via correctAdaptive(). Use Profile{} for roll or pitch and
Profile::yaw(hz) for yaw (MultiRotor_Init uses one tick, not T2). Rate
in rad/s. Return the completed axis allocation in MAX model units and
the effective battery/density scale together after correction; repeat the
held pair on divider ticks. The rate prediction uses previous power,
then the new scaled input changes power. Zero the disturbance derivative
on ground, not the residual or filtered state. Never use normalized PX4
torque directly. Caller still owes the scale calculation, freshness,
flight state and allocation identity. Other orders, helicopter dynamics and flight qualification are not covered.
ObserverSection shares double direct-form histories with VerticalObserver.
PX4 NotchFilter and LowPassFilter2p use float coefficients and do not
expose the four-delay residual shift. No observer is linked into flight.

QuadRateLoop.hpp joins these kernels in an offline, synchronous 4X
replay. No work queue, arming, uORB, actuator driver or flight access.
The default step() method takes post-tracker 4X body-rate targets.
For angle mode see below. FPV is not covered. Supply tracker outputs (body rate, acceleration and jerk),
yaw-removed unit tilt, ENU up acceleration, FLU gyro, tilt cosine, flight
and independent pre-flight flags, thrust percent and allocation gain
scale. These inputs are not generated here. Use the 800 Hz sample
clock and 400 Hz target cadence from ctrl_Main; do not duplicate 250 Hz
SITL samples. Replay starts cold: zero prior allocation and hover.
A bad phase/time or invalid input invalidates the loop until reset.
The first tick has no allocation; allocation_time holds on divider ticks.
Each request uses the previous gain scale and previous hover estimate.
The new allocation supplies updated effective gain and realized axis
values to the observers, not the unrestricted request or rotor percentages.

QuadAllocation.hpp returns MAX model units and diagnostic nonlinear
rotor percentages in reference order only. PX4 sequential desaturation
does not implement this hover-limited collective raise, lift-curve yaw
ratio or synchronous observer feedback. The default curve and priority
are fixed to the source baseline; no vehicle-specific tuning. Revisit
configuration, actual tracker and mode logic, sensor timing, reset and
authority boundaries before any live connection. Host assertions in
test/quad_rate_loop.cpp exercise saturation, divider hold and rejection.

Angle mode: reset(true) then stepAngles(), starting with ground samples
to seed yaw. Supply roll/pitch tilt-vector components (not Euler angles)
and the continuous yaw goal already unwrapped by the command layer. The
measured yaw must be from the same yaw/twist decomposition as sample.tilt.
On the ground the caller must follow measured yaw until a command replaces
the held target. Mode mismatch or invalid input requires a reset.
AngleTracker uses PX4 matrix vectors and quaternions; a generic slew or
trajectory limiter lacks the coupled radial TD3 derivatives, yaw TD4
and MAX feedforward contract. The 400 Hz step filters acceleration using
the prior level-frame tracker state, then computes the new body-frame
target and derivatives. Use the roll/pitch angle gain for yaw here, as
in Ctrl_Attitude.cpp:4456,4553. The wrapped tilt correction is bounded
by 4*pi, below the source's raw 350 limit. No new tuning parameters.

Test angle_loop.cpp with assertions enabled. This is numeric replay, not
a real-time task: no live sensors, automatic mode transitions, arming or
motor interface. Store loop state off the task stack when integrating;
compiler frame sizes alone are not runtime stack or timing evidence.

## Manual SITL scheduler
kty_control start is a separate ground-only shadow on INS2, triggered
by estimator_attitude. It requires a matching vehicle_imu sample at
exactly 800 Hz. The stock 250 Hz x500 is deliberately rejected, not
upsampled. Check counters with kty_control status. PX4 work queues and
uORB provide scheduling and transport; native mc controllers do not
implement the MAX ESO / tracker / allocation order. No startup change,
advertisements, flight-mode logic, arming, actuator writes or board task.
The zero collective, measured yaw hold, level goal and inactive precontrol
are diagnostic inputs. Body rates use integrated FRD increments with FLU
signs, vertical acceleration uses rotated delta velocity minus standard
gravity, not a claim of MAX sensor preprocessing equivalence. Lost
cadence, IMU or attitude epochs and stale samples break continuity;
the next accepted sample seeds a fresh observer and divider. Thresholds
are diagnostic guards, not validated flight deadlines.

## Vertical numerical loop

Use reset(true, true) and supply a HeightControl::Input each observation.
The 400 Hz branch runs before attitude demand using the current vertical
ESO correction. Position and takeoff use different asymmetric TD4 limits;
the default ZSenseOrder of 2 selects the three-state error filter, not a
second-order low-pass. PX4 PositionControl lacks that translated filter,
the signed duration boost and ESO force feedback. Reuse the angle tracker's
smooth response and derivatives. No new user gains. See ctrl_Position.cpp
4045–4378, 4413–4482 and TD4.hpp. Invalid input breaks the replay even
on a held tick. A fresh ground allocation must precede airborne tracking.

Provide home height, resolved climb limit, idle and minimum percentages.
Supply height commands at the 400 Hz target update; observation-only
ticks validate the inputs but do not enqueue commands. Position sets an
absolute height (cm), Velocity requests ENU cm/s (+500/-400 default
limits), Takeoff accepts a relative height >=10 cm only on the ground.
Use Continue after a one-shot event. A takeoff goal follows the ground
position until airborne. Completion switches back to position control.
Lock resets tracker position at the command instant; from velocity it
brakes with track3 and latches measured altitude only when measured speed
is within 10 cm/s and x2, x3, x4 are all within 0.3 in their native units.
That tick still uses track3 velocity feedback. Positive ground velocity
requests use the normal launch ramp, zero/negative requests stay idle.
See ctrl_Position.cpp:452–475,506–533,541–568,4048–4076,4125–4185,
4220–4274,4371–4380. The detected-state shadow only continues the ground
hold. There is no new external command subscriber or arming path.
The reference duration persists across ground ticks; a KTY epoch reset
clears all history. Acceleration here is the control navigation measurement,
not the vertical ESO estimate. The test uses an ideal sensor for both
measurement paths. test/height_loop.cpp uses a scalar lag plant, not a
vehicle, mode machine, motor mapping or physical flight test. No height
command is enabled in the live ground shadow.

## Coupled horizontal replay

Use reset(true, true, true) and supply both input records every tick.
HorizontalControl replaces roll/pitch goals on divider ticks; the caller
retains yaw and owns navigation validity and command admission.
The previous yaw TD4 rate supplies turn compensation, not measured gyro Z.
The stock PX4 PositionControl velocity PID and thrust mapping cannot supply
the MAX radial response, heading filter, wind subtraction and coupled
angle limit. Reuse PX4 matrix vectors and rotations. No added gains.

Scope: ctrl_Position.cpp 2804–2896, 3828–3863 and 3944–4025, successful
Ctrl_Attitude.cpp 1036–1044 setter. Default hold cap 200 cm/s, no inherited
route speed. TargetVelocity_1 uses half the radial derivative. The command
uses T3 directly, not the jerk integrator. Route transition states,
TAcc readback, wind estimation and overrides are not implemented here.
Supply estimated ENU wind acceleration, not simulator wind or truth.
Velocity goals are post-command-layer ENU; negative limits disable clamps.
No live mode or actuator interface. test/position_loop.cpp couples all axes
to an ideal lag model with instantaneous state measurements; it is not
flight, estimator validation or evidence of general load adaptation.

## SITL navigation fixture

Manual kty_control start -n uses the existing estimator_local_position
callback after estimator_attitude publication. Require matched timestamps,
four valid position/velocity flags, finite NED data including az and the
same strict 800 Hz IMU contract. Convert to ENU centimetres. Capture the
first valid pose as hold reference; after one ground allocation exercise
the numerical airborne branches with this fixed goal and zero wind input.
nav holds counts completed calculations, not successful station keeping.
The vehicle remains disarmed. No publication, actuator access, flight
state inference or authority: heading_good_for_control is still false.
Local az is a velocity derivative, not a validated equivalent of MAX's
control acceleration getter. No estimator reset, origin change, missing
sample or invalid interval may carry an old reference into the next run.
The no-argument ground-only mode remains independent of position validity.

## Internal 4X state

Use reset(true, true, true, true) for post-allocation state detection.
This ignores externally supplied airborne and precontrol flags. A 400 Hz
update uses realized collective percent, vertical ESO hover percent, ENU
control acceleration (cm/s²), tilt cosine and rate estimates. The new
flags in Trace are for the following observer/control cycle. The ordinary
enabled path uses the 1.5 Hz fourth-order and 5 Hz second-order low-pass
filters with zero history. See Ctrl_Attitude.cpp 300–390, 2034, 4416,
4598 and 4917–4921. Reuse ObserverSection with selectable Butterworth
pole fractions. No additional gains. PX4 land_detector is separate: it
does not implement MAX precontrol latches or these ESO-based transitions.

Manual SITL kty_control start -s uses this state with the same navigation
inputs as -n but no synthetic airborne transition or takeoff command.
State and crash flags are diagnostics, not vehicle state, authorization,
or emergency handling. No forced airborne entry, battery learning or
debug bypass. Reset of the numerical loop clears all latches and filters.
The position_loop plant uses a separate physical ground-contact condition
that is never passed into the control law. Landing criterion and crash
timers need independent validation on realistic inputs.

## Gazebo x500 non-actuating profile

Set PX4_KTY_X500_SHADOW=1 with PX4_SIM_MODEL=gz_x500 (4001) to
start the native multicopter land detector and kty_control -x instead of
rc.mc_apps. Start kty_estimator -g separately with the 800 Hz setup.
A mismatched model or failed start does not select a fallback controller.
The ordinary startup path is unchanged without the opt-in. This is boot
selection, not an exclusive runtime lock against other publishers.

-x adds private actuator_motors_s construction to -s. No publication,
no arming. Gazebo x500_base link poses use FLU; x500/model.sdf assigns
CCW at FR/RL and CW at FL/RR. MAX 4X references the opposite drag signs
(Ctrl_Attitude.cpp 2017–2026), so change the yaw basis before limiting,
retain FLU realized feedback, and reorder index [3,1,0,2]. Do not use a
second PX4 allocator. Reuse the native message and leave unused channels
NaN. The diagnostic linear ESC span maps 10–100 percent to 0–1 assuming
THR_MDL_FAC=0 and nonreversible motors, not a calibrated thrust model.
PX4 ESC limits, actual rotor speed, feedback and authorization still need
validation before any output. Zero normalized control is NOT disarm.

## Native ESC stop-only integration (SITL)

PX4_KTY_X500_STOP=1 on gz_x500 selects -o instead of -x. The controller
publishes only all-NaN stop frames on the actuator_motors schema alias
kty_actuator_motors. Normal frames carry the matched IMU sample; input
loss/stop invalidates that timestamp. The native GZ ESC mixer subscribes
to the alias instead of actuator_motors and cannot return finite motor
values in this profile. The final ESC boundary also forces zero velocity,
including actuator-test and failsafe overrides. This is a stop-only
transport test, not a positive thrust path. No platform arming changes.
The shared uORB advertised bit cannot exclude another publisher; the
separate topic excludes ordinary allocator traffic, not arbitrary writers
to that alias or direct external Gazebo commands. No flight authorization.

## Disarmed Gazebo rotor response test

PX4_KTY_X500_BENCH=1 with gz_x500 only: same private -x computations,
normal motor values inhibited. Only PX4's explicit actuator_test override
can move one simulated rotor. The GZ ESC sink checks motor mapping,
Commander disarmed state, interlocks and fresh valid KTY navigation,
rejects speeds above 250 rad/s and limits each continuous test session
to 750 ms. Faults latch until native test mode ends. It checks every
2.5 ms in simulation time independently of controller callbacks. These
are bench limits only; no flight gains or commands. STOP takes precedence.
The Gazebo command stream, not upstream actuator_outputs or echoed
esc_status, is authoritative for this test. Joint sensors are external
evaluation only. No protection against failure of the simulator itself.

## Short backlog in the x500 STOP numerical loop

MAX ctrl_Main.cpp:715–757 runs ESO correction, every-second-tick control,
then ESO feedback. Only -v with -o can supply hidden samples from the
native queue. A separate 4-deep kty_control_history pairs the exact IMU,
attitude and local state; independent latest-only topics cannot reconstruct
these triples. The live local publication remains the sole trigger.
Only one or two missing 1250 us ticks, at most 2500 us old at consumption,
can advance the existing shadow state. No interpolation, new epoch,
invalid navigation, calibration/identity change or stale history is
accepted for catch-up. Otherwise the existing interrupt/reseed path applies.
Historical ticks and missed allocation slots are separate counters. They
cannot publish a timestamped motor frame or count as live service. The
stored feedback is the numerical plant's allocation, NOT applied thrust.
This is not an actuator hold or a recovery policy for enabled outputs.

## Live shadow receipt (-o, SITL only)

kty_control_receipt records the exact IMU, attitude and local position
passed to a live allocation, only after publishing its all-NaN marker.
No history-only tick, interruption marker or failed marker gets a receipt.
Join marker_timestamp and imu.timestamp_sample to the motor message's
timestamp and timestamp_sample. Compare the full sequence starting at 1
to shadow allocations after stopping the estimator, and require zero
receipt errors. Do not infer completeness from ULog dropout counts.
Independent latest-only topics cannot preserve this input set atomically.
The history queue is for suppressed estimator ticks and must not accept
live samples. The receipt queue is diagnostic only: no feedback into the
loop, retry, arming permission, or proof that the ESC consumed a command.

## Ordinary multirotor adaptive rate notches

QuadRateLoop uses a separate RateSpectrum per axis at 800 Hz. Share the
80-entry trigonometric basis, never the window or tracking state. Reset
clears windows, peaks, counters and filters. No runtime allocation.
Input is the acceleration LP result before either notch, not raw gyro.
PX4 gyro_fft operates on gyro data with a different window and transform;
it cannot supply this 80-slot, every-tick normalized complex spectrum.
The reference computes float sine/cosine of a float phase, then accumulates
in double. Use bins 0..39, power 4 times squared magnitude, search above
5 Hz. The first band excludes the second with a half-bin inset; the
second excludes the full updated first band. Thresholds use 0.1 times
the last effective axis gain b, scaled by 1.3 to acquire or 0.7 to retain.
Tracking slews both center and width with 0.3/Hz and bounded differences.
Clear only after more than 0.7 seconds of misses. Band 2 accepts the
reference manual override in (5, Hz/3 - 5); all three default to zero.
No new tuning parameters. A tracked center is not proof of an active
filter: bypass if Hz <= 2.2*(center+width/2). Coefficient changes retain
both paths' independent shifted residual histories, effective next tick.
Reference: ESO_AngularRate.hpp:16,63–99,140–178; Ctrl_Attitude.cpp:
1615–1618,1749–1751,4964–4988; ordinary ARM init_ft and run. Only 400
and 800 Hz were compared. This path is numerical SITL, not motor authority.

In STOP mode only, the receipt also brackets the NaN marker write with
two diagnostic copies of sensor_gps instance 0. The single-slot uORB copy
returns the latest report and generation under the same node lock.
Compare both against the independent GPS log: unchanged old generation
after the marker means the next report was not yet visible, even on a
shared simulation timestamp. A changed generation inside the bracket is
ambiguous. Zero timestamps are unavailable. Neither copy establishes the
estimator's consumed generation or grants output permission. The first
snapshot can only veto a STOP-mode live marker: missing, mismatched,
future, expired, non-3D, fewer than five satellites or invalid velocity
interrupts the loop before recording a successful allocation. Use the
ordinary receiver and simulation input checks, not a new accuracy test.
The second snapshot is diagnostic only. This is not atomic with a later
GPS publication; an unobservable same-stamp loss remains possible.

Yaw command at each 400 Hz angle update (Ctrl_Attitude.cpp:1385–1450,
4435–4486,4517–4541,4553–4578; TD4_SL::track3): Angle supplies the
existing continuous tracker-domain goal, Rate supplies rad/s and Lock
requests braking from Rate or retains the angle goal. A held Lock is
not a repeating angle command. Keep x2..x4 across airborne transitions.
The measured rate is the level-frame ESO rate, not the raw gyro. Lock
completion uses inclusive thresholds of .001 and .05 rad/s. Its update
still uses track3 feed-forward, not the next update's angle feedback.
Detected-state navigation shadow requests hold, following measured yaw
at each ground allocation. No input authority, stick mapping, live offboard
mode, automatic geographic alignment or new motor output is implied.

Yaw command injection (numerical loop only): supply one event on the
400 Hz target update, then Continue on intervening target updates. No
event queue on observation-only ticks. Repeating a relative event commands
a new offset from the moving tracker; Continue does not. Angle is still
the existing continuous tracker-domain goal. Absolute subtracts tracker
yaw and alignment; Offboard subtracts aligned Euler yaw instead. Both
wrap the difference with signed half turns preserved. Relative and
OffboardRelative add unwrapped offsets. Switching from rate/locking
seeds x1 with unaligned airframe Euler yaw, not the loop's twist yaw.
Ordinary setters also reseed coming from Offboard. The Offboard modes
use the commanded yaw rate in both the error derivative and the TD4
velocity feed-forward. Use explicit YawReference values in radians and
rad/s; missing required data invalidates the loop. No guessed declination.
Ctrl_Attitude.cpp:1218–1229,1270–1276,1318–1328,1370–1378,4286–4287,
4487–4516; TD4.hpp:515–565; AC_Math.hpp:71–80. No live Offboard
subscription, admission logic, arming permission or actuator authority.


Horizontal command state (ctrl_Position.cpp:656–659,838–846,876–885,
2857–2896,3782–3904; TD4.hpp:336–400). Supply Position or Velocity
in the existing ENU units at the 400 Hz target update. Continue holds
the last command; observation-only ticks do not queue events. A new
epoch starts in braking with current measured velocity. Ground position
hold follows the measured location; no tilt is commanded on ground.
The detected-state shadow only uses Continue. No live velocity source.

Outside braking, estimate remaining velocity using the projection of
the filtered acceleration demand (TD3_Lite 15/15/25) on velocity.
Ordinary Lock ramps deceleration at 2000 cm/s³ after each target update;
a command limit above 50 cm/s² overrides the 600 default. LockFast
zeros expected velocity on entry. Neither request restarts braking
while already locking, nor moves a position hold. After 400 updates
at zero target, latch measured position plus 0.5 s of measured velocity.
The transition tick still requests zero velocity. The reference wait
counter survives intervening modes unless a lock branch resets it;
the KTY epoch reset clears it. No new tuning parameters.

Horizontal Offboard events here are numerical inputs at the same 400 Hz
boundary, not PX4 Offboard admission. Both use explicit feed_velocity and
feed_acceleration, ENU cm/s and cm/s². OffboardPosition adds the radial
position correction (goal in cm, 1500 cm/s default correction cap), half
its derivative and the full acceleration feed. OffboardVelocity ignores
goal and applies half the supplied acceleration. Neither uses the manual
velocity branch's turn compensation or angle clamps. Continue retains
the event; on ground the position target follows the measurement and
tilt remains zero. No timeout, authority or live subscriber is implied.
Reference: ctrl_Position.cpp 918–931,997–1006,2899–2971,3828–3863,4447.
The independent horizontal modes are not the OffBoard3D route branch.

Vertical Offboard numerical events at 400 Hz (ctrl_Position.cpp:1113–1123,
1192–1199,4079–4124,4260–4273,4371–4380; TD4.hpp:515–565,605–642):
OffboardPosition uses absolute ENU goal, feed_velocity and feed_acceleration
(cm, cm/s, cm/s²). Its position correction is limited to +500/-400 cm/s;
the supplied velocity is added separately. OffboardVelocity ignores goal,
clips supplied velocity to +500/-400 and tracks acceleration with track3.
Continue retains the event. On ground a position request needs at least
10 cm above current position and nonnegative velocity, or a velocity
request needs at least +10 cm/s. Both require nonnegative acceleration.
If eligible, advance the tracker before applying the launch ramp; otherwise
reset to measured height and idle. This does not admit live commands.
The independent horizontal and vertical branches are not OffBoard3D.

OffboardTimeout is an offline numerical mode step, not a subscriber or
flight-mode authority. PX4 commander offboardCheck checks aggregate message
freshness, not MAX's separate Z/yaw/XY clocks. Reference: M32_PosCtrl.cpp
148–149,1318 (50 Hz), FlightMode_OffBoard.cpp 35–38,178–211. Start on mode
entry. The basic step assumes the enabled, non-manual, no-nav-command
branch; stepReceiver below adds the airborne manual window. Supply monotonic microseconds and which axis groups
the decoded message would refresh. Evaluate lock requests before setters,
repeating every mode tick strictly after 1 s. Use fresh Continue events
between mode ticks. Repeating ZLock also reseeds tracker position during
hold (ctrl_Position.cpp:506ff). Without RC, both Z and XY older than 2 s
request RTL before handling any new message; discard that message. RTL
is only a result, not a maneuver. Re-enter after this result or clock
rollback. No tuning, arming, flight task or actuator changes.

Offline local-target probe (test/LocalTarget.hpp only): feed the generated
MAVLink message 84 payload after routing. PX4 mavlink_receiver.cpp:1194–1207
already replaces ignored NED fields with NaN; trajectory_setpoint cannot
preserve the original mask or payload. MAX MavlinkRCProcess.cpp:2982–3006
passes the raw fields through ModeMsg doubles. FlightMode_OffBoard.cpp:
237–488 uses paired XY validity, velocity-gated acceleration, NED/ENU
to ENU cm conversion and the same yaw mapping for both frames. Only local
NED and local ENU numerical cases are covered (not offset, vision or body).
The latter is a MAX extension, not a claim of MAVLink frame support.

The source reads afy outside the paired guard at 354 and 428. With both
velocities present, ignored nonzero/nonfinite afy is a MaskConflict, not
a command. Force, unsupported frames and nonfinite consumed values are
also excluded. These are explicit test boundaries, not MAX equivalence.
Stage inputs on copies, use refresh only for Ready results, evaluate the
timeout before overlaying accepted groups, and discard on RTL. Caller
provides measured/aligned yaw. No live routing, authority or clock changes.

OffboardTimeout::stepReceiver (offline, airborne, no navigation command):
use monotonic microseconds since boot, not time relative to mode entry.
Use this entry point consistently when simulating RC. PX4 ManualControl.cpp
140ff uses stick movement, not the MAX 45–55 inclusive neutral range and
elapsed time since last deflection. The startup window is strictly under
1.5 s even with takeover inhibited; inhibition prevents renewal only.
During manual ticks discard messages, apply the decision and clear the
three command clocks to zero. Loss of RC then tests age from boot, so an
immediate RTL request is possible. This is not an RTL implementation.
Input channels are finite 0–100; invalid available channels or invalid
required motion inputs require re-entry. Supply measured FLU velocity
(cm/s), tracker yaw and alignment (rad); no truth or native yaw fallback.
Only MAX defaults: 5 deadband subtracted for translation but not yaw,
500/400 cm/s vertical, 80 deg/s yaw, 1500 cm/s horizontal and 600 cm/s².
References: FlightMode_OffBoard.cpp 35–38,117–212, TimeBase.hpp 71–74,
119–138, Modes.cpp 946,958, ctrl_Position.cpp 766–811,4447–4462,
Ctrl_Attitude.cpp 4980. No receiver subscription or authority.

OffboardMode is an offline 50 Hz step with the position controller enabled.
PX4 Commander.cpp:2462ff uses arming/landed hysteresis; navigator/mission_block.cpp
implements PX4 mission delays, not MAX's RC counters or Offboard priority.
Supply airborne from MAX flight state and taken_off from the enclosing mode
session (latched even across submode changes), not simulation truth. Ground
exit precedes RC takeover, even with takeover inhibited. Low throttle <30
requests disarm on sample 501, or sample 8 after takeoff or throttle >35.
Throttle and yaw both <25 request on sample 16. With RC absent the counters
pause. A request ends this offline mode instance; no arming or motor action.

Pass only initialized events after routing. Command 0 means no event.
For 93, 112 and 115 duplicate identity includes the four source/frame bytes,
command and all 16 double representations. Relative delay counts the
admission tick; negative 112 remains pending. Negative 93 uses sampled
RTC seconds of day (not boot time), comparing only seconds or minutes
and seconds when higher fields are omitted. Nonfinite duration or missing
required RTC is invalid in the probe. During navigation, suppress the
normal timeout checks but retain the clocks. Manual control cancels the
command; 1084/1086 denote preaccepted target groups and cancel it even
without a refreshed group. Apply control first, then overlay target groups
only on dispatch_target. Global decoding, other navigation and inflight
commands, ACKs and mode authority are not implemented here.
References: M32_PosCtrl.cpp 148–149,376–380,1318–1345; FlightMode_OffBoard.cpp
75–235,509–511,625–639; NavCmdProcess.cpp 1585–1665,1680–1701,2132–2146.

Offline CONDITION_YAW (115). Call Output::apply on fresh Continue inputs;
supply airframe yaw and alignment at admission. The first mode tick issues
one angle setter; subsequent ticks read QuadRateLoop::yawTrackError()
from the preceding allocation. Invalid feedback ends the probe command
with InvalidYaw, not success. Both XY and Z lock throughout when ready.

MAX NavCmdProcess.cpp:1716–1763 and Objects/navcmdprocess.o differ from
standard message semantics. With parameter 4 zero use (90 - parameter 1)
degrees converted to radians. Otherwise parameter 4 itself is the relative
radian offset, negated if parameter 3 is positive. Parameter 2 is unused.
Do not substitute PX4 mission behavior. Ctrl_Attitude.cpp:1148–1163,
1218–1229,1270–1276 and AC_Math.hpp:71–80 take abs before modulo and
subtract a full turn for a remainder above pi. A negative result passes
the strict <0.01 test even near the opposite heading. Finished means
only that the reference handler exited, not that physical heading was
reached. This behavior is for offline comparison, never live authorization.

Offline global target probe (test/GlobalTarget.hpp): message 86 after
routing. PX4 mavlink_receiver.cpp:1311–1361 couples XYZ, uses a different
map and applies terrain height. MAX MavlinkRCProcess.cpp:3015–3039,
FlightMode_OffBoard.cpp:509–601, ctrl_Position.cpp:942–957,1134–1145,
1165–1171 handle XY and Z independently. Supply the selected XYZ map
and horizontal offset, separate selected Z offset, and local home Z in
cm. Leave unavailable references unset. Project E7 coordinates using
a copy of PvtInput::Local, then subtract XY offsets. Global Z subtracts
the vertical offset; relative Z adds home. Reuse message 84 NED feed
and heading mapping, not its float position fields. Velocity alone
requires no map or altitude reference.

The MAX handler treats terrain Z as relative to home and renews timers
even when a position setter fails. The probe instead rejects terrain
position, missing required references or invalid coordinates atomically.
Only dispatch Ready events to OffboardMode; do not use this probe as a
live target source. Reference selection, freshness, home acquisition,
ACKs and flight authority are outside this numerical comparison.

HomeReference (offline) models Ctrl_Attitude.cpp:171–272,427–471,4923–4924
and Sensors.hpp:74,98–132, not Commander/HomePosition.cpp or the live STOP
anchor. Supply selected inputs at the MAX throttle-update boundary. With
attitude control disabled, capture local Z and yaw, local healthy XY and
global XY separately. Invert global ENU cm plus offset at the resulting
latitude, preserving +180 degrees. The global getter can retain a previous
value; global_stored is not freshness or permission to navigate. A failed
inverse never marks global_updated. Z and yaw are unavailable before first
capture rather than assuming the source's static zeros.

With attitude control enabled, freeze before takeoff. Losing position
readiness clears local XY validity until a new disabled capture, not Z.
Pass snapshot.z to GlobalTarget::Reference::home_z for relative altitude.
The RTL sensor-relative getter is different: capture one of 16 baselines
per disabled call, pause the scan while enabled, and choose the smallest
of the saved/current minimum float trust, first slot on ties. Return the
current minus saved sensor Z. Only finite nonnegative representable trust
and finite heights participate. Reset the whole object on epoch change.
No new live subscription, Home publication, RTL or actuator authority.

Offline GlobalSelection (kty_estimator/GlobalSelection.hpp) is distinct
from the PX4 global position publication and NavigationErrors::Choice.
Neither supplies MAX's instantaneous 16-slot optimal global queries.
Provide one coherent snapshot of source flags, LT_health, xy_trustD,
z_trustD, projection maps and Position_Infs offsets, in MAX units.
Horizontal cost is the norm of the first two LT_health entries plus
XY trust. Vertical cost adds the third entry and Z trust. XYZ takes the
norm of both costs for the same slot. Scan ascending global slots with
the required source flags; only a strict improvement over 99999999 or
the prior score wins. Nonfinite costs cannot win. Selection does not
guarantee noise data availability or a valid reference.

HomeReference::Input::useGlobal takes the XY winner plus current control
position. GlobalTarget::Reference::useGlobal takes horizontal map and
offsets from XYZ and vertical offset from Z, not XYZ. No fallback from
missing XYZ to separate XY and Z. Never substitute current sensor minus
filter position for stored offsets. MAX MeasurementSystem.lib ms_position.o
(af3beddca6a3), get_OptimalGlobal_XY +0x48–190, Z +0x46–148,
XYZ +0x4e–e8; Ctrl_Attitude.cpp 444–448, ctrl_Position.cpp 942–957,
1134–1145. Numerical consumers only: no live LT_health or offset producer
is assumed here and no estimator selection or actuator authority changes.

GlobalStability (offline only) reconstructs MS_Position +0x475c..0x50f6.
Each enabled axis starts with health 200 and three decaying envelopes.
The second envelope uses VelocityErrorFilters +8 on XY but
PositionErrorFilters +16 on Z; both use absolute velocity error +8
in the health target. Stable axes refresh Position_Infs midpoint/time;
loss destroys the check, not the stored offset. On reacquisition the
envelopes and LT_health restart. copyTo supplies numeric fields only,
never validity, flags or authority. The caller supplies finite filter
states, timestep, clock and gates; upstream filter/gate derivation and
runtime freshness remain unverified. No live connection.

GlobalErrorObserver connects NavigationErrors::Channel to GlobalStability
before correction for offline XY/XYZ PVT replay. MS_Position +0x4110..475c
initializes position from the error and velocity from zero, then filters
the IMU-rate first difference using MS_OFFSET slots 8..11. Z stability
tests position-rate span for both gates (+0x500c, +0x5052, +0x5074);
XY uses position span for the narrow gate. Loss preserves offsets within
a receiver session; a different session clears them (KTY isolation rule).
GlobalPvtGate::observeDelayed uses NavigationErrors::lookup before store.
MS_Position +3f7e..4110 tests the new-report flag (+384), not the outer
availability flag (+400). A repeated report keeps the original delayed
position snapshot even if feedback changes the ring. TD4 still advances.
Call update or updateZ each tick first and reset the gate alongside the
navigation session. Missing history, out-of-range delays and invalidated
snapshots wait for a new report instead of using zero-filled or clamped
history. These are KTY guards, not claims of startup parity.

GlobalPvtGate::updateZ handles fixed ENU s_z bindings only (type 1 data).
MS_Position +21b0 reads Z directly; +3e88..3f30 marks global and relative
sources wide but only global as global. Range sensors are neither.
Use a fresh gate on binding changes. The offline gate.observe adapter
maps s_z to group 1 using delayed Z only. The same TD4 and stability
logic as XYZ runs on Z; XY is ignored, including in peer feedback.
The live two-receiver channel still rejects group 1. No range sensor
driver, tilt conversion or new navigation publication is activated.

GlobalPvtGate (offline only) models global ENU sv_xy and sv_xyz, Sensors.hpp
types 16/18. MS_Position +0x1aee..1cf6 accepts a readable available packet
with positive sample_time; repeated timestamps skip integration and age
out strictly after 2 s. The timeout branch clears XY/Z but not the global
type flag. New timestamps, including older ones, use the supplied sample
interval for trapezoidal integration and 0.07 position pullback, including
the acquisition tick (+0x21dc, +0x22f0, +0x39b8, +0x3d48). Global sets
both +56 and +88; +40 and +104 track XY and Z. Reset gate and observer
together on receiver replacement. The offline adapter requires a delayed
sample to offer a slot. This is not a freshness policy for live flight:
do not replace KTY receipt, session or revocation guards with these rules.

GlobalFeedback replays the normal XY and Z correction tails offline
(MS_Position +0x63ec..64f0, +0x669c..6a1e, +0x6f98..748a). Apply once
to the prediction and delayed history and once per GlobalErrorObserver
peer before the next observation. Use NavigationErrors for history and
accumulator storage only, not its separate live channels or correct()
in the same replay. Peer delays come from GlobalPvtGate. The Z acceleration
term changes velocity-rate bounds, not the previously captured offset.
Requires finite, preweighted inputs, valid poles and matching IMU phase.
No upstream weighting, bias rotation, reset branch or live authority here.

VerticalFeedback (offline normal Z branch, MS_Position +0x56d2..5944,
+0x6d90..6fb6) takes an already selected, initialized Z source, valid
MS_OFFSET gains, positive dt, the signed timer-read gap in seconds, and
the MAX attitude quaternion at that source's delay. Call prepare once,
then apply GlobalFeedback to history and peers. Weight from position-rate
span is independent of the velocity-rate span gate for bias. A null
quaternion models a lookup leaving its identity destination untouched;
it is NOT authorization to accept missing attitude in flight. The
body-frame bias is separate from the ENU history acceleration correction.
Does not implement source arbitration, secondary Z transfer, reset or
the attitude history lookup itself. No runtime registration.

HorizontalFeedback replays normal XY correction (+0x6128..63ec) offline.
Each position gain uses its own velocity-error span. Velocity gain and
quality use the norm of both spans. X and Y peak decay differ. Call
prepare only with a selected source; rate integration precedes the gates.
HorizontalCapture covers the unacquired branch (+0x5c00, +0x6a20..6d60)
with caller-ranked stable local and wide candidates. On success applyPeer
once per eligible slot and leave acquisition. Only populated history is
changed. Reset capture on loss of acquisition. No ranking, live source
switch, permission change or runtime activation is implied.

HorizontalSelection (offline MS_Position +0x595a..6128, +0x6520..65fc,
+0x6d64 and +0x74d4) ranks 16 correction slots. Supply distinct initialized
observers with current group/presence and the MAX +88 flag. This is not
GlobalSelection. A stable local source has priority for correction, but
a wide candidate below span 120 seeds initial velocity first. Loss above
span 300 with no stable local clears the selected index immediately; the
acquired flag alone persists up to 3 s. Never treat acquired as permission.
step handles initial history/peer reset. For a valid selected index call
feedback.prepare with Decision::correct (even disabled rates integrate).
This does not enable runtime switching or relax PVT revocation.

VerticalSelection replays MS_Position +0x50f8..56d2 and the +0x5ccc
acquisition reset offline. Supply 16 distinct, initialized observer slots;
trust and long_trust are z_trustD and z_LTtrustD, wide is flag +88.
The main source minimizes short-term cost with incumbent hysteresis.
Auxiliary challengers must have span <50 and improve on the running
long-term score by more than max(25, 30%). The transfer uses the old
residual before clearing it on a change. Call feedback.prepare once
with the selected peer only on Decision::correct. On loss with no stable local source,
a still-valid non-wide incumbent integrates once without feedback.
Retired incumbents and missing replacements with a stable local source
remain KTY fail-closed guards, not ARM parity claims. No live arbitration, hardware authority or flight qualification.

VerticalSelection::correctBank combines selection and the normal Z
correction instead of calling step and prepare separately. After all
delayed observations, resolve the selected delay in MAX attitude history,
apply to state and history, then update every valid Z peer once, including
the source. Supply distinct peers and a non-mutating attitude resolver.
Run XY separately and call nav.store once after both axes, not per sensor.
This is offline only; no estimator output or sensor authorization.

VerticalSelection::correctWithHistory reuses the owner’s GyroHistory
offline. MS_Attitude get_history_AttitudeQuat uses current heading times
current correction (normalized), then the delayed gyro integral, normalized
again. Provide MAX-frame factors, not raw PX4 heading; alignment and frame
conversion remain caller responsibilities. KTY stores float integrals and
rejects missing or overrange history instead of clamping to the oldest.
A failed lookup leaves the Z pass with its identity fallback. No live
sensor registration or additional ring allocation.

NavigationCycle (offline normal path) shares the PX4 history ring and
KTY observer state. PX4 ring operations alone cannot coordinate MAX
selection, peer corrections and the common +65fc write counter. Keep
the cycle on its owner, not the hot stack. After prediction, update
and observe each distinct active slot (including duplicates) once; step
performs Z then XY then one store and retires the borrowed slot pointers.
Omitted slots cannot vote; process loss through the gate to reset peers.
Use positive finite rates, monotonic accepted ticks and reset the cycle
with the observer bank and history on epoch changes. No live authority.

NavigationCycle::stepPx4 is the offline KTY-frame alternative to step,
not a second pass. It uses current HeadingFrames and tilt alignment with
the delayed FRD integral as in KtyEstimator; only a successful query
is converted to FLU-to-ENU (same convention as KtyControl::compute).
The native gz bridge reverse transform is tied to simulator types and
is not linked or queried. State and packets remain ENU cm; body_bias
remains MAX FLU. No bias injection or runtime publication is enabled.

NavigationCycle::observeReceiver binds one fixed KTY PVT device per
offline slot. Both Ublox drivers supply ENU cm and cm/s, current Z trust
also as long-term trust, and -1 to preserve the registered sensor delay.
Do not reuse the half-interval attitude target. Use the receiver's own
projection and MSL-based Z, or its paired compensated PvtLever values
once, never a common-origin reprojection. KTY rejects retired epochs,
stale receipts and unpaired configured arms. Recreate the bank on a device
change. No sensor subscription, live navigation or actuator authority.
For nonzero antenna offsets, update PvtLever once per new PVT receipt
(including unavailable fixes), not per prediction. The prior offset and
compensated report both belong to one device and receiver epoch; equal
timestamps alone do not identify a receiver. Changing devices requires
a fresh offset pair and a new slot bank.

Offline NavigationCycle::predictPx4 precedes observeReceiver and stepPx4
on each accepted IMU sample. Supply the current aligned FRD-to-NED
attitude and uncorrected specific force (m/s²). MAX +0xc4..1b6 subtracts
the previous FLU acceleration offset only for the Up projection. Do not
pre-subtract it on all axes, confuse it with gyro bias or propagate twice.
Abort and reset the whole replay bank if prediction fails. This path does
not replace the live diagnostic prediction or enable output.

In the native x500 STOP -v probe, log kty_estimator_receipt alongside
kty_imu and sensor_gps. Unlike control receipts (only successful shadow
allocations), these mark actual estimator reads even during acquisition
and loss. Match by epoch, IMU sequence and sample, not publication time.
Require contiguous receipt attempts and check for missing GPS payloads.
The first magnetic instance is recorded before validation. A read does
not authorize use. No subscription or control feedback from this topic.

Pass the same NavigationErrors bank to predictPx4, observation and step.
At prediction time MS_Position clears all 120 position and velocity
history components of each unacquired group. This is not a ring reset:
retain timestamps, write phase, other axes and the new acceleration.
Use prior readiness, not report availability (XY can coast after loss).

GlobalPvtGate treats an explicit receiver end differently from a temporary
fix outage. End or epoch change discards the projected map, velocity,
delayed sample and observer together. Keep the device and epoch watermark
to reject late reports; a different device still needs a fresh bank.
This extra KTY transport rule is not a MAX internal memory-layout claim.

Offline IMU epoch boundary: call NavigationCycle::resetImu with the
first accepted sample time before pushing a new gyro integral. Supply
the complete owner-resident gate, peer and public slot arrays, not just
currently eligible sensors. Do not reset once per receiver. The call
clears navigation readiness, bias, pending votes and history validity,
retaining configured gains and receiver identity/retirement. Packet
stamps and gyro stamps use the same monotonic microsecond clock.
Reset attitude, input trackers and lever pairs as in KtyEstimator's
restart branch. A device change or clock restart needs a fresh owner.
This is a KTY lifecycle guard, not a MAX receiver timeout.

Offline heading replay: call HeadingFrames::earlyMagnetic before step
with the same finite score bank and saved selection, boot microseconds,
confirmed ground and the three per-slot exclusion bits. An absent flight
report is not ground. A write changes the absolute frame and initial
ID, not the magnetic correction or the selected slot. This is not wired
to live KtyEstimator: the single selected PX4 field cannot stand in for
three independent MAX roles, and their exclusion flags are not mapped.

Offline magnetic role lifecycle: supply one GetMagnetometer result per
role per tick, including failures. MagneticRoles uses the MAX 10 MHz
timebase and checks getter age; the caller owns sample validity, lock
and registration. The SLAM byte comes from registration, not slot ID.
At phase 20000 call scanMagnetic with finite aligned NED fields, then on
tracking ticks pass roles.excluded to earlyMagnetic, not to the ordinary
score selector. A missing role contributes no score. Reset both banks
for a new replay. Do not apply this getter timeout to native PX4 reports.

MagneticReplay is host/offline only. Its low-pass coefficients and feedback
use a private recurrence with ordered fused operations; the
default control path retains its original arithmetic. Supply a MAX getter result, its
sample period in seconds, 10 MHz timestamps, compensated sensor axes
and independently rotated field. Acquisition initializes the two
10 Hz direct-form sections per axis only above 19.9 Hz; neither PX4's
single 2-pole filter nor two identical sections match these poles.
Use private magnetic poles for the LP state and TrackingDifferentiator for
the separate IMU-rate path. LP changes only on a different timestamp.
The one-second getter expiry normally precedes the internal two-second
duplicate branch. Neither rule replaces native PX4 input validation.
No in-flight trust decision follows from successful numerical replay.

For closed magnetic offset replay, call MagneticReplay::observe for all
three slots (including absent getters) then finishHeading once after
tracking arbitration. Pass the rotation from sensor to integral axes.
Only a changed stamp after acquisition advances the LP comparison.
The stored point is unshifted. Losing the stream invalidates this point
but preserves the offset; use a fresh bank for a new independent replay.
The next tick subtracts that offset before rotation, never from LP input.
This is offline learning, not a PX4 calibration parameter write.

For raw MAX-axis replay configure MagneticReplay::Mount with MS_OffsetRol,
MS_OffsetPit (degrees) and AirframeCalib (float wxyz). The two negative
angles form one rotation vector, not Euler rotations. Standard sin/cos
replace the MAX lookup interpolation in this offline adapter. Use
observeMounted only for this input convention. It applies the learned
offset before rotation, skips mounting for internal role 2 and rejects
unconfigured external roles. Never reapply it to calibrated PX4 FRD.

### Ordered heading replay (offline only)

HeadingReplay owns the raw magnetic bank, two DaoTrack states and one
HeadingFrames selector. Start fresh per run. Pass the fixed 513-element
sine grid (one turn, repeated endpoint) to mount, observeDao and step.
This is a math input, not a stream of reference states. Its precision
matters. PX4 matrix rotations and the expanded TD polynomial do not
preserve the fused operations of the original feedback loop. No shared
control filter, uORB publication or runtime selection is changed.

For each valid gyro tick, push the FRD integral into GyroHistory as usual.
Feed sample for all three magnetic slots (FLU integral, 10 MHz stamps),
expire both DaoInputs and call observeDao for both tracks even on loss.
The joint argument maps FLU to ENU. Pass the same prior joint to step.
It performs tracking arbitration, returns the yaw increment in radians,
rotates the horizontal DAO values and completes offset learning. Apply
replay::increment({0., 0., delta}, grid, joint) once before tilt feedback.
Use absolute_enu for the first DAO connection, not the native NED factor.
The basic step assumes tracking has started and no fixed yaw;
it does not replace startup alignment, calibration or sensor validation.

### Ground attitude feedback replay

AttitudeReplay is an offline companion to HeadingReplay. For default acquisition
without an external INS, use startDefault instead of predict until pending_dt
is set. The first 3000 accepted samples use 30 times the acceleration gain
(float multiplication); later waiting ticks use nominal gain. Eligibility
is external, not inferred from gravity. Phase saturates at 3000 while waiting.
On alignment the filtered force seeds FLU-to-up tilt, its derivatives reset,
and nominal tracking starts on that same sample. Run heading and correct
immediately, then use predict on subsequent samples. Direct predict on a
fresh instance is still available for tracking-only traces.
Use a fresh instance per IMU epoch. Call predict once with FRD rad/s, FRD
cm/s^2, seconds and the tracking gain. Feed the resulting integral to the
heading and history paths. Pass the returned heading delta (radians),
absolute_enu and selected weight to correct once. Do not pre-rotate joint.
A null Aid selects the gravity-only path. A non-null Aid is a covered
delayed FLU sample plus the selected ENU acceleration (both cm/s^2).
Use the separately filtered gyro for the strict one-degree/s bias gate.
A zero weight still applies heading. Bias changes the next gyro tick only.
After a rejected correction retry that pending tick or discard the replay
epoch; do not consume another observation on the same pending state.

The matrix library supplies vectors and quaternions, not the fused
operation order of GyroIntegral +44c or MS_Attitude +3cd0. The offline
adapter reuses TiltCorrection for unaided steps and ReplayMath for fused sums. It
does not select position sources, infer flight state, initialize alignment,
publish attitude or replace the running estimator.

### Ground position replay

PositionReplay.hpp consumes accepted IMU ticks (microseconds), filtered FLU
specific force (cm/s²) and two timestamped ENU velocity inputs (cm/s).
It is an offline tracking-phase companion to AttitudeReplay, not a publisher
or a live estimator. Keep the full-rate history off the flight stack.
Use it between predict and correct; never consume a rejected tick. Pass
a null aid when the selected ID is negative. On IMU restart call reset(first_accepted_imu_us)
before alignment. Do not start the five-second clock at tilt alignment;
that would omit the initial 3000 samples. Slot age still starts separately.

Slots 6/7 reuse PositionTrack storage and PositionSelection arbitration.
Use Input::fromEnu for MAX velocity reports in frame 0: types 8/16 are
XY, 9/17 Z and 10/18 XYZ. Pass latency and sample period separately in
seconds. The target adds half the period. Any type change restarts the
track, including v_xy to sv_xy. Missing, unavailable or failed reads must
supply an empty Input. Position-only and rotated frames require separate
processing; this adapter rejects them rather than treating them as ENU.
The bool constructor is for existing PVT traces (16/18, delay already
combined). These are replay inputs, not new live sensor bindings.
Registration seeds the stamp. The third changed receipt starts the age
clock. Velocity changes are impulses at the IMU rate; held reports continue
TD4 with zero input. The initial gain ends at 3 s; eligibility requires
age strictly above 7.5 s and real history coverage. A positive score after
5 s latches suppression of nonpositive corrections. Keep the explicit FMA
envelopes and separately rounded divisions for ARM replay; these are not
a change to production floating-point flags. No truth or EKF2 input.

For default MAX boot traces without a registered INS, resetAcquisition()
once with fresh attitude and heading instances. Call acquire instead of
startDefault on each input through alignment. It writes filtered FLU force
to Acc_Mid on each accepted waiting tick. Sample the magnetic field even
while warming. On the first pending_dt, call referenceStep, update and
correct at that same timestamp; update owns the single aligned write.
Never reset the ring at this transition. Use predict on later ticks.
The local warming tag is not a MAX status. For traces beginning already
aligned, resetReference() starts with an empty ring instead.
Supply ordered gyroReport(boot_us, index, data_error) events before update.
Only a primary gyro error clears the latch and restarts its five-second
clock; this does not flush the tracking history. The audited MAX driver
call sites pass false. Do not infer this flag from calibration, timeout
or PX4 clipping. A trace starting mid-session needs the preceding events
to reconstruct the latch. The PX4 restart policy is unchanged.

Reference status is scoped to the aligned tracking path. resetReference()
prepares phase 20000 for the first aligned tick, not a raw pre-alignment
sample. Feed gyro events in boot time; each accepted tracking update models
a completed heading call, including a scan with no usable magnetometer.
The scan ends at 30000. A subsequent tick that enters with IErr set promotes
30000 to 50000 before evaluating that tick’s score. referenceReady() reports
only this latched MAX status. It proves neither heading quality nor current
aid availability and must not authorize outputs, arming or control.

For continuous registered INS replay use resetAcquisition and acquire for
the first 3000 accepted samples, then acquireTransferFromPvt for slots
6/7 on every decision. It consumes the two ENU velocity reports, not a
caller-selected ID. It assesses prior history before writing this tick's
force. A retained slot alone does not qualify: a readable, timestamped
INS and a selected score strictly above 0.6 are required. A rejected IMU
tick must not advance either track. Use acquireTransfer instead only for
isolated tests with injected arbitration.
Keep sampling the magnetic field. Wait for pending_dt before referenceStep,
update and correct. The history and nominal TD4 derivatives survive transfer;
the accepted completion tick advances force twice but gyro only once.
TransferInput uses a native INS quaternion and an externally supplied slot
and score. This is not a live device registration or a PX4 flight input.

For isolated registered INS decision tests only, use resetTransfer() at the
3000-count decision point instead of resetReference(). While waiting, call
transferStep once per decision with the INS snapshot, the selected position
slot and its score, and the native MAX integral quaternion. The stamp is a
nonzero marker, not a new-report test. A failed gate ends at 3001 after the
common increment. The first eligible entry at or above 4500 writes the
normalized correction, sets ins_fixed and allows aligned tracking that tick.
Only consume the correction on success. Invalid quaternion protection is local.
No external INS is registered here; ordinary GNSS is not a transfer source.

For single calibrated FRD logs, call HeadingReplay::sampleCalibrated after
every accepted startDefault or predict, passing the latest consumed field
and its publication time in microseconds (zero if absent). Do not skip the
first 3000 ticks: MS_Attitude +253c calls Heading before alignment. Heading
+141c..142a returns after filtering without scanning at these counts. Keep
that magnetic state for the first scan. Do not call sample a second time.
A false return means the field is absent, not that the IMU must restart.

For aligned MAX reference runs, use a fresh HeadingReplay per session and
call referenceStep instead of step before PositionReplay::update. Supply
boot microseconds and confirmed ground state explicitly. On the aligned
tick it scans the three fields only. Apply the returned yaw increment once
to the prior joint. On subsequent ticks it uses the previous offset for
early magnetic alignment before normal arbitration. INS_FIXED comes only
from the completed transfer: it suppresses the seed rotation and makes
early or first non-SLAM DAO absolute resets identity. It does not suppress
source selection, the stored residual offset or subsequent delta feedback.
No flight output uses this status.

Pass the DAO registration role as the final observeDao argument; the
default false matches the eight audited MAX GPS registrations. Call for
both slots on every tick, supplying unavailable on getter failure. A valid
acquisition captures the role once. Loss clears tracking but retains the
role byte until reacquisition. A changed device or epoch also forces a
fresh acquisition in KTY. A SLAM baseline can win and correct residual
heading, but does not consume the first non-SLAM alignment opportunity.
dao_fixed sets on a positive DAO candidate and clears when neither slot
reports availability. In contrast, frames.dao_connected survives complete
loss and reacquisition until the replay session is reset.

For a raw MAX DAO baseline only, pass an explicit mount pointer after the
SLAM flag. Reuse HeadingReplay::mount with MS_OFFSET roll/pitch and the
four AirframeCalib floats in wxyz order. Apply the composite after the
delayed gyro rotation in the quaternion product. Do not pass this pointer
for already calibrated PX4 inputs. A supplied invalid mount is rejected,
not replaced by identity. This is a local guard; MAX consumes the four
floats without testing the ReadParamGroup result at +0xd12.
Compare squared horizontal projection strictly against (length/2)^2,
rounding each product before addition. On rejection clear the active
tracker; reacquisition seeds its value with zero derivatives.

Offline velocity frames: call the matching PositionReplay::Track::resolve
immediately before dispatching the tick. For new velocity packets, frames
1 and 5 use yaw only from the current joint and the delayed FRD gyro ring
(previous smoothed delay); frame 4 uses the supplied SLAM angle. Rotate XY
before differencing, preserve Z, and do not reset on a frame-only switch.
The local coverage guard rejects missing history rather than treating a
saturated ring index as valid. No live velocity provider is enabled here.

### Native x500 takeoff and hold experiment (SITL only)

PX4_KTY_X500_FLIGHT=1 with gz_x500 (4001) selects -f instead of the
shadow profiles. STOP takes precedence. Do not combine profiles.
Use the native bridge, 800 Hz IMU and IMU_INTEG_RATE=800, a local GCS
heartbeat, kty_estimator start -v and normal Commander takeoff after
preflight. No forced arming. Set MIS_TAKEOFF_ALT before startup (0.5 to
5 m, tested at 2). Only default vertical takeoff and subsequent hover
are supported, not arbitrary mission setpoints or landing.

The ground detector and KTY controller run before arming. On Commander
armed AUTO_TAKEOFF the first live allocation accepts relative Z once;
Continue retains the Z profile, ground XY lock and yaw lock through
AUTO_LOITER. KTY publishes allocated thrust for the native land detector
and actuator_motors for the native mixer; no stock controller/allocator.
The matching kty_actuator_motors message is a separate freshness gate.
ESC polling independently vetoes stale (>10 ms) KTY input, lost navigation,
mode/arming loss and test overrides. Revocation after launch latches off.
This is a single-run simulator interlock, not an airborne recovery policy:
loss of control or an unsupported mode can stop motors in midair. Use an
isolated simulation only. No hardware controller, landing or safety claim.

Set PX4_PARAM_IMU_INTEG_RATE=800 **before** PX4 starts sensors. Use a
1.25 ms physics step and 800 Hz IMU in the native Gazebo x500 test model.
Changing integration rate on a running queue can leave gyro and accel
samples out of phase even when both integral durations read 1250 us.
Check synchronized timestamps before takeoff; restart a skewed test.

In buffered x500 SITL (STOP or FLIGHT), VehicleIMU can drain consecutive
pairs in a single callback instead of merging them during latency catch-up.
This requires aligned sample times and empty integrators on entry, one
sample per integral, and both streams pending to continue. The queue-length
bound and native gap handling remain in effect. No sample is synthesized.
This does not relax the control deadline or guarantee timely motor updates.

### DirectLand (offline only)

Host test: test/direct_land.cpp. No startup, mode change, disarm or
actuator interface. Not used by the x500 flight experiment. PX4
FlightTaskAuto::_prepareLandSetpoints uses MPC altitude thresholds,
range crawl and triplet position, not MAX's home-relative sentinel,
post-braking XY capture or parameter-dependent speed transition.

Replay the ordinary direct branch of MAX FlightMode_RTL.cpp:64–78,
100–137, 233–284, 1297–1355 and 1578–1646. No pilot override, precision
sensor, alternate site or fallback flight. Enter only when airborne and
position-ready. Pass NAV_LAND parameter 7 in metres (NavCmdProcess.cpp:
1331); absent/nonfinite means slow descent, not a zero ground altitude.
Use ENU centimetres, positive range above ground (+infinity if absent),
and the MAX flight flag, never simulation truth. PC_maxAutoVelDn=350
and PC_LandVel=50 cm/s (ctrl_Position.cpp:4474,4492). The velocity
helper limits the replay domain to positive inputs up to 400 cm/s.

Step at 50 Hz. Supply the XY/Z hold states after braking and the
position-controller enable bit, not raw sensor availability. An enable
failure during descent returns to entry. Failure at entry ends this
slice (MAX step 1 is outside scope). Keep each applied decision until
the next 400 Hz allocation, then use Continue on subsequent ticks.
A RequestDisarm records terminal intent only. Its fields describe the
last source commands; apply refuses it, WaitPosition and Invalid. Stop
the replay on terminal intent or invalid data; never reuse old inputs.
Contact, rebound, MAX confirmation and Commander auto-disarm are distinct.
