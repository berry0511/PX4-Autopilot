# KTY control — PX4 4001

Not flight qualified. Do not use previous test procedures to arm hardware.
Use the KTY board overlays and [startup instructions](../../../ROMFS/kty_common/README.md).
The startup scripts invoke `kty_control start` only after the estimator, native
land detector and PX4 control allocator have started.

All four targets build KtyControl.cpp. The estimator supplies KtyControlHistory;
only the last current tuple may actuate. PilotModes selects guidance from
Commander (Stabilized, Altitude, Position, Takeoff, Hold or Land), never from
the build label. Both pilot and automatic commands share ObserverClock,
one QuadRateLoop, MAX state reporting and NativeAllocation. Do not use an
automatic-only flight to qualify the manual input path.
H743-v2 uses the receiver and Commander.
Use the board wiring from its PX4 airframe. The controller consumes the
selected manual_control_setpoint, not input_rc. PX4 selects the source, validates
it against COM_RC_LOSS_T and owns arming, failsafe mode and actuator inhibition.
SITL supports native Gazebo X500 auto takeoff, hold and normal AUTO_LAND.
For all KTY targets the Commander takeoff event/time follows the first valid MAX
airborne observation after arming (sample age at most 50 ms). Loss of contact
in PX4 is not a physical lift timestamp. PX4 still owns the land detector,
home position capture, auto-disarm interlock and disarming. PX4 arbitrates
LAND and HOLD, including during the ramp. The controller consumes the
selected mode, not a parallel cancellation request. On the ground either
mode removes climb thrust and differential torque. In flight HOLD brakes
without selecting descent. A new TAKEOFF transition can start a new ramp;
reacquiring horizontal measurements is not a new request.
In flight DirectLand brakes, then tracks the unnudged PX4 FlightTaskAuto
landing speed profile (MPC_LAND_ALT1/2/3, MPC_LAND_SPEED, MPC_LAND_CRWL,
MPC_Z_VEL_MAX_DN). The high leg also respects MPC_Z_V_AUTO_DN without
lowering the existing base/crawl speeds. Only a valid bottom distance enables crawl. Otherwise
the shared function uses height above home or the local vertical origin.
DESCEND with vertical feedback uses MPC_LAND_SPEED; without a vertical
reference it targets a downward acceleration, not a guaranteed speed.
Readiness requires valid descent and crawl speeds and a valid maximum.
Route limits are independent. Once valid, the complete six-parameter
landing profile is retained on a rejected update. Before the first valid
route, no path is generated. Without valid landing heights, LAND retains
the checked base descent speed without height interpolation or crawl.
The maximum and altitude bounds are generated from native parameter YAML.
Failsafe modes and repeated takeoffs in one process are not qualified.

Timing.hpp derives numerical steps, filters and control spacing from each build.
Gazebo SITL/HITL: 250 Hz IMU and control (4 ms). H743 native/SIH: 800 Hz periodic observer
(1.25 ms), 400 Hz control. Physical board rates must be measured separately.
KTY publishes vehicle_thrust_setpoint then vehicle_torque_setpoint in FRD.
While disarmed under PX4 allocation, the same publisher sends zero pairs at
the control cadence without requiring RC or navigation. These carry no sensor
sample ID and never enter flight feedback. Disarmed pairs are never flight steps.
Offboard handover, calibration, inhibition and arming suppress these periodic
pairs. Use kty_control status to check the disarmed counters separately.
PX4 control_allocator alone generates actuator_motors. The stock mixer, DShot
and Gazebo ESC retain PX4 arming, test, idle, timeout and failsafe behavior.
A zero setpoint is not disarming. Do not assume loss of a setpoint stops
motors. PX4 absolute HRT deadlines drive INS2, independently
of IMU callbacks on hardware. Gazebo instead supplies the native 4 ms
lockstep clock via snapshot arrival; a timer alone cannot consume a virtual
sensor step. The estimator publishes calibrated interval means (FRD
angular velocity and gravity-compensated up acceleration) with both source
endpoints and the attitude/nav epoch. Drain the history queue to check
continuity, use only the newest snapshot, never integrate a delta twice.
A still-valid snapshot can be read again. The earlier of both endpoints
is the only wire ID, must advance, and must remain within two observer
periods at final submission. Model ticks never refresh it. Match allocator
feedback by wire ID and map to the recorded divider tick. Response fitting
consumes at most one causal gyro endpoint per allocated step. A cached
reading alone is not an additional learning event. A single pending reply
may wait up to two control periods for a later gyro endpoint, without
extending drive prediction. A missing allocation breaks adjacency.
The vertical predictor freezes drive through a gap. On reacquisition it
uses a single update with weight min(1, max(1, missed ticks) * dt / lag).
One missed step preserves normal smoothing; after one lag of missing
model time the previous reseed behavior is unchanged. This is a KTY
interpolation, not a measurement of motor state or a change to freshness.
A confirmed stop immediately after a gap still clears the frozen drive.
Vertical gain updates require a new acceleration endpoint after the preceding drive.
Skip missed deadlines; do not catch up. Reanchor after a skipped step
without banking a command. While processing input, three control periods
plus the age limit without publication revoke via the timing fault path.
A snapshot already invalid at production is rejected. A valid snapshot
aged out waiting for a scheduled read cannot advance ESO or send output.
Reserve 250 us inside the publication window, not a measured WCET guarantee.
Only in a continuing pilot ALT/POS ground climb, a single over-age result
may be discarded without clearing the last publication. Recheck the stick
and source. Never resend, restamp, or bank its increment. Repeated expiry,
withdrawal or authority loss still clears. During this specific skip a
clear-only wake enforces the same progress bound even without new IMU
callbacks (subject to scheduler latency). No general outage watchdog.

Debug 743 [15/16/17] count valid cache reads, aged slots and missed
wake events. [18] counts progress faults. [55/56] count observer-only ticks
and timestamp rejections. [0]=1 also identifies waiting without a live step.
If the first arm-session fault is 12, [26] is 1 pre-arm, 2 future or 3 old;
[57] is candidate age in us (-1 future). Except on HITL [21/22] are history
stamp to read and observer entry to commit check in us for this fault. Status
peaks are wall time including preemption, not CPU time. Real scheduling
and stack high-water marks still require bench validation.
There is no separate KTY arm handshake, RC whitelist or arm-cycle lockout. The current PX4 state and the current calculation determine
publication. A rejected input is not a disarm request. A subsequent valid input
can produce a new setpoint in the same PX4 arming interval.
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
older than the observer tick, once per publication window. This is not an output watchdog.
The projection still reflects the latest received motor sample, not a
guarantee that every publication was delivered. See test/native_allocation.cpp
for host-side batch, delay and geometry checks.

Heading aid is not a motor permission. With current tilt and navigation the
same loops consume propagated attitude when magnetic correction is absent.
When position or horizontal velocity is invalid, exclude XY targets
until both recover. An airborne POS pilot with heading aid retains ALT
stick control and the live vertical loop. Otherwise keep level attitude and zero vertical
speed through the Commander handover; LAND/DESCEND retain the descent
intent. This does not request a mode change. It requires valid attitude,
height, vertical speed and acceleration; no blind descent on invalid Z.
IMU clipping remains a separate invalid-input fault, not a heading event.

## Airframe response and feedback

The physical profile uses PX4 CA positions relative to CG, CT in N at
full drive and signed KM in m. It requires independent quad axes,
positive motor trim, principal inertia KTY_JXX/JYY/JZZ (kg m²), motor lag
KTY_MOT_TAU (s), drive minimum KTY_MOT_IDLE and actual quadratic fraction
KTY_MOT_QUAD. CA does not identify inertia, motor curves or time constants;
THR_MDL_FAC describes inverse compensation, not the physical curve. These
are airframe specifications, not per-airframe control gains. Only change
them on the ground and restart. X500 uses one design file in SITL and
HITL. Standard SIH thrust is linear. The generic real H743 has no airframe
specifications; three zero inertias explicitly retain the unqualified
reference profile. It must not be treated as a configured aircraft.

Project each normalized mixer column through the physical moment row;
divide by inertia and apply the MAX differential unit conversion. Schedule
its thrust derivative around a bounded hover operating point updated from
the existing vertical ESO only with live interior allocations in free flight.
This does not estimate inertia or CG. No velocity envelope increase: M32
velocity demand is scaled to the selected 1 m/s envelope. Convert both
measured and requested cm/s to the original 30 cm/s per error unit before
computing the radial tilt limit. The native 15 m/s scale is not commanded. All four ESO predictors use a common lag.
KTY_MOT_TAU remains the configured lag for inverse dynamics and response
fits and the fallback for all four observers, including yaw (formerly
one tick). The yaw inverse law is unchanged. Existing nondefault values now also apply with zero inertias.
Check stored values before migration. Invalid lag rejects configuration.

Three zero inertias select the reference baseline KTY_B_ROLL,
KTY_B_PITCH, KTY_B_YAW (defaults 5.5, 5.5, 1). These are positive angular
accelerations per internal differential unit, not PID gains or motor lag.
The input checks (0.1 to 100) are numerical guards, not flight-qualified
limits. Known inertias retain physical derivation; the two baselines are
never multiplied. KTY_VREF stays optional and independent (default off).
Change on the ground and reboot. Check active base values with
kty_control status; data[44..46] show effective values, not stored parameters.
Both profiles use the same bounded three-axis residual
estimator on fresh, interior, ordered allocation receipts in eligible free
flight. Normalize integrated drive and gyro change by the same elapsed
block duration so sampling jitter alone cannot qualify a constant input. Reference gain uses unit slope; changing the output curve does
not add a second inverse in this path. The reference fit is a KTY extension,
not a claim of MAX inertia identification. It requires excitation and a
settled environment, does not inject motion, and cannot guarantee stability
on takeoff. A freeze holds the current correction and discards pending fits.
A full control reset restores unity. The ratios are not persisted.

Diagnostic array 38..41: accepted and late counts, maximum and latest
sample-to-first-consumption us. 42..46: physical profile flag, lag and
current R/P/Y effectiveness (rad/s² per internal unit). 47..51: invalid
motor frames, missing feedback ticks, current and peak held age us, pending
configuration. A missing CA reply is not a stop, a new arming gate or a
measured zero. Freeze gain learning and omit stale torque prediction.
No guarantee of motor stop on a full upstream outage.

Static profile changes require a complete restart, not a single-module
restart. KTY builds read the allocator geometry/method and slew configuration,
the thrust curve and the controller profile at startup. Stored changes do
not discard current allocation reports. Airmode updates remain live. Do not
change motor mapping or profile during operation. Data[51] reports a stored
matrix/model difference, not approval to fly.

Data[52..54] are command-stamped per-axis residual gain multipliers. This
KTY adaptation supplements MAX, not a claim of recovering another MAX routine.
PX4 ARX/RLS estimates dynamic coefficients recursively; here the motor model
is specified and we need a finite, resettable slope with a free intercept,
excitation and correlation checks. Use 25 x 20 ms rate increments against
integrated, lagged allocated input. A bounded, one-second blend updates
only on distinct valid allocation samples. No excitation commands are sent.
Use the scale and multipliers from the original demand for ESO feedback.
First consumption may be one observer tick late; reuse lasts less than a
control interval from first receipt and duplicates cannot refresh it.
No torque measurement, fallback actuator command or stability guarantee
during sustained loss of actuator_motors. Keep this build off aircraft.

KTY dedicated HIL_ACT and SIM_GZ_EC outputs use their startup ranges
and assignment. Only the learning eligibility uses the land detector's
1 Hz heartbeat plus 250 ms scheduling margin. Ground contact, freefall,
descent, near-ground state and lost heartbeat inhibit learning, not output.
This does not change IMU freshness or land detection.

### Pilot velocity approach

POSCTL uses the same 100 cm/s span for intent and the 50-unit radial
error scale. Filter the force entering horizontal disturbance estimation
with a fourth-order 50 Hz Butterworth at the nominal observer rate.
The 5 Hz direction path and the order of limiting and compensation
are unchanged; these paths are not phase matched.

The M32 radial tilt cap uses measured speed error. For active POSCTL
stick only, KTY additionally projects the small-angle velocity remaining
in the MAX tilt tracker during leveling onto that error. This is an
approved extension, not a claim of MAX equivalence. It can only reduce
the proportional request, not reverse it. The speed target, measured
velocity, yaw feedforward, neutral braking law and automatic guidance
are unchanged. Expect a softer approach to target speed.

### Power and oscillation (A)

Keep control_allocator as sole motor writer, including its native yaw
desaturation. No extra yaw pre-scaling. FunctionMotors owns the sole inverse,
including actuator test. THR_MDL_FAC follows the PX4 parameter update;
a curve change invalidates pending fitting pairs. The driver applies native
endpoints once. Native reversible configuration is not evidence that MAX
supports reversed flight. The X500 and SIH retain their specified output spans.
Physical learning uses the derivative including full travel; the zero-inertia
reference gain is already in the compensated domain. Do not identify inertia
or pure delay from the fitted multiplier. Yaw response fitting models configured rotor lag just like roll and pitch.
A one-tick fit is not equivalent and missed a growing physical yaw case.

KTY_VREF is the calibrated **pack** voltage at the base effectiveness, not
cell count, OCV or boot voltage. Zero explicitly disables voltage scheduling.
No automatic tuning can recover this physical anchor from bus voltage alone.
Battery instance 0 must be the propulsion supply. Use selected barometer
pressure and the same device's fresh sensor temperature, not default air
temperature. The gz pressure adapter has no valid temperature without a
fresh airspeed temperature source. The product of available factors schedules the three axes;
neutralize missing terms and slew changes in flight. Missing configured
voltage or temperature/pressure suspends learning. Device or calibration
changes drain pending observations. A growth warning freezes residual
learning until the next arm; it never commands an output or a mode. Never feed the already
learned residual back as baseline. All physical parameters are reboot-only.

After successful publications only, check same-axis rate and requested
differential for three growing oscillation periods. Preserve samples across
liftoff, reset on command loss or control reset. One warning per axis per
arm, no change to commands, mode or arming. This is not a safety interlock.
KTY_ESO / KTY_HITL data[57] when data[25] != 12: bits 0..2 latched
roll/pitch/yaw warnings, 3 density usable, 4 voltage usable and enabled,
5 learning environment unsettled. Failure 12 retains age in this slot.

ALTCTL/POSCTL manual climb and descent use MPC_Z_VEL_MAX_UP/DN as
positive spans (m/s). MAX subtracts the centered 0.1 deadband without
rescaling: the KTY defaults 5/4 yield +4.5/-3.6 m/s at full travel.
An 8 m/s span yields +7.2 m/s in both intent and velocity tracking;
there is no second 5 m/s manual ceiling. Manual yaw rate uses
MPC_MAN_Y_MAX (deg/s, KTY default 90) without deadband subtraction;
zero requests yaw lock. These are commands, not guaranteed body speeds.
Check saved overrides before use. No new parameter or rate-loop tuning.

POSCTL manual horizontal speed uses the lesser of MPC_VEL_MANUAL and
MPC_XY_VEL_MAX, refreshed on parameter updates. A zero or unavailable
span uses the existing XY lock instead of a velocity request. The MAX
unscaled stick deadband leaves 90% on a single axis; diagonal demands
are capped at the vector span. The same span scales stick error. This
does not change vertical guidance, automatic navigation, braking or
tilt limits. A speed setting is not a qualified flight envelope.

### Vertical brake and commit diagnostics (debug_array 744, KTY_ZT1 or KTY_ZT2)

Read by ID, not array position in the log. 743 and its first failure keep
their existing meaning. 744 is best effort on the same latest-value topic,
at most 50 Hz, avoiding 8 ms before and 24 ms after the nominal 743
heartbeat. A slow consumer may still miss frames of either ID. The H743
HITL build does not publish 744 so the handshake stays on 743 alone.
There is no new actuator or logging configuration. Check sequence gaps and
use the original sensor timestamps; a publish is not evidence of SD storage.

* [0] attempt sequence; [1] successful assisted pilot commands in this
  capture window. If zero, **ignore all vertical fields**. Only successful
  airborne assisted pilot commits are sampled, from either vertical stick
  direction outside the deadband through 2.5 s after the last such input.
  The release timestamps [27:29] and [49:51] remain descent-only. Bracket
  climb release using [6] and [8,9] with the sample times [2:4] and [4:6];
  do not assume every stick edge was logged. This is not a full receiver log.
  Split timestamps below are whole seconds and remaining microseconds.
* [2:4] earlier IMU endpoint; [4:6] stick sample; [6] centred throttle;
  [7] PX4 nav state; [8,9] actual HeightControl input command and resulting
  mode (Position 0, Takeoff 1, Velocity 2, Lock 3, OffboardPosition 4,
  OffboardVelocity 5, Continue 6). [10..13] up position, velocity, acceleration
  and projected IMU acceleration in SI. [12] remains the navigation
  derivative (IMU fallback if nonfinite) for comparison. The height error
  now uses [13], the same gravity-compensated sample as the vertical ESO,
  converted once to up-positive cm/s^2. Not the ESO output or a new filter.
  [14..18] reference speed, commanded
  speed, acceleration, error and boost in MAX units (cm, s).
* [19..23] ESO hover %, ESO acceleration cm/s², height demand %, published
  collective %, earlier allocator collective % (NaN if missing or undated).
  [24..26] window min/max stick and max published collective. [27:29] first
  observed down-to-neutral commit sample in window (0 if none); [29] count
  of Lock requests. [43:45,45:47] allocator model tick and motor publication
  time (not a physical motor measurement); [47:49] arm; [49:51] first
  neutral stick sample; [51] age at commit check in us; [52] landing idle;
  [53] reference height cm; [54:56] model tick; [56] ESO gain.
* [30..42] independent latest reject record. Only valid when [57] > 0:
  cumulative rejection count, reason (1 pre-arm, 2 future, 3 expired),
  [32:34] check, [34:36] gyro end, [36:38] accel end, [38] history packet
  stamp to read (us), [39] observer entry to check (us), [40] new history
  read (0 cached), [41:43] reject arm. [57] repeats remaining including
  this one. Deduplicate on rejection count and check time. Events may
  coalesce; never attribute a repeat to a subsequent flight or commit.

KTY_ZT2 (same 744 packet size, scheduler and ID) extends **only** the
unused half of an unmixed publication copy. Always test [1] and [57]
before decoding either half. Mixed reports, missing stage metadata and
non-finite brake jerk stay ZT1. Old names never imply extensions.

* Success only ([1]>0, [57]=0): [30] vertical ESO predicted force cm/s²
  with prior drive and prior valid feedback cosine; [31] current
  HeightControl cosine (NOT the cosine inside [30]); [32] complete demand
  jerk cm/s³; [33] drive % before this feedback. Use [30] directly.
  [34,35] missing and feedback reacquisition counts before this observer step,
  modulo 65536 since module start, including observer-only steps.
  [36] bits 0..3: missing now, drive known before feedback, prior drive
  time causal to a new acceleration, fresh history. These flags alone
  do not prove a gain change. [37..42] six timing fields below.
* Reject only ([1]=0, [57]>0): [2:4] original model tick, [4..9] six
  timing fields of that rejection, not the later retry. The legacy
  reject arm, check, reason, history freshness and repeat rules remain.
* Timing fields: observer entry minus tick, entry minus history read,
  output entry minus observer entry, final check minus output entry (us),
  history generation high/low 16 bits. The last two durations sum to
  entry-to-check; the first two overlap. Wall time includes interrupts;
  not CPU time, allocator completion, or direct evidence of preemption.
  No added timer reads. Not all suppressed slots reach output. No
  per-axis feedback timestamps, attribution of individual task switches,
  motor delivery or guaranteed sampling are implied.

### H743 TIM1 RPM diagnostics

kty_rpm is an lp_default worker started on the physical KTY H743
profile. It does not run on INS2, command motors, enable telemetry, or own
the native driver. It takes one bounded flat single-core critical snapshot
at a time from the existing TIM1 rings. It never reads a partially committed
record or keeps a pointer into the rings. esc_status group time and speed
are insufficient to identify a new per-lane packet. Use kty_rpm_trace
(merge "kty_rpm_trace 0 N" for N = 0,1,2,3 if an SD profile already
exists). Instances follow physical output; malformed output IDs go to
instance 0 for diagnostics only. Merge by epoch and poll_sequence before
checking for gaps; the native logger consumes one message per instance
per iteration, so avoid multiplexing 400 polls/s on one subscription.
At 400 polls/s expect about 40 kB/s before logger overhead. Monitor losses,
logger write rate, scheduling jitter and RAM on the board before use.

Output is zero-based physical, motor one-based logical. Only paired means
TX evidence matched. Require drive separately for a normal quad group.
Discard gaps, stale sequence numbers and mismatched epochs. The logger
can also lose packets. Idle stop words without active drive are thinned
to one per second per output. packet_type and payload are meaningful only
for result KTY_BDSHOT_DECODED (4). Type 2 is a temperature byte, not
independent thermal proof. For fresh normalized speed require nonzero
rpm_sequence, type zero and a canonical period; value is eRPM/100.
Mechanical RPM needs a verified pole count. No ESC sample clock is implied.

The optional finite apparent_tau_ms event estimates the 20-80% response
of an isolated large code step between stable speed plateaus. Apparent
delay includes host and acquisition timing. This limited diagnostic
does not establish true motor lag, voltage or temperature validity; it
does not authorize a gain or T change. Normal flying may produce no steps.
Never command a maneuver for this observer. Do not use it as a controller.

The separate nonqueued kty_rpm_model is an experimental prediction input.
On H743 the TIM1 worker checks the whole map, sequence, DMA, drive and
canonical speed or EDT evidence. It fits squared speed versus squared
drive with one poll delay on a grid relative to KTY_MOT_TAU. Each 4 s
window needs >=300 fresh speeds per output, positive correlation with
R² >0.90, >5% residual improvement, and agreement across lanes and two
windows. Only faster responses in the tested range qualify. Blend 2/3
toward the estimate, bounded below by 80% of configured lag. No claim of
thrust measurement. The observer reads one snapshot per live tick: no
hold on bad data, loss of producer (>10 ms since decode), any lane
older than 30 ms, rearm across the evidence window or missing allocation.
Revocation is at detection, not instantaneous detection of a wire fault:
the worker runs every 4 ms. KtyPilotStatus.prediction_tau records seconds
selected on sampled pilot ticks; KTY_ESO[43] remains configured lag.
In airborne Altitude/Position, neutral and down stick are not ground idle.
They can use a qualified fit. Stabilized low stick, ground, landing idle,
historical ticks and missing allocation remain excluded. Never hold a
stale fit through braking. Independent qualification of yaw, transient
fallback and CPU is pending; this is not cleared for flight.
