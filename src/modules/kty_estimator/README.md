# kty_estimator: IMU diagnostics and bench navigation

The KTY targets exclude EKF2, ATT and LPE. No fallback.
KTY builds also exclude estimator bias/selector inputs to vehicle acceleration
and angular velocity, and estimator fault feedback to vehicle air data. The
estimator-dependent relative and GNSS barometer autocalibration paths are not
built for KTY, regardless of SENS_BAR_AUTOCAL. Native sensor voting and stored
sensor calibrations remain; verify their provenance before bench use.

### Vehicle cold start: magnetic heading

MAX scans once; a negative seed on slot 0 cannot be promoted by merely
selecting that slot again. KTY defers that scan before its first vehicle
output. Require verified cold disarmed status and fresh, nonvertical,
calibrated and tracked field within the same 0.30–0.90 G seed interval.
After a failed check require one second of advancing samples on the same
slot, device and calibration, within 10 degrees of the recovered vector
in the gyro-stabilized frame. Before first output also require horizontal
projections within 5 degrees of the starting direction and within 3 degrees
of each other (calibrated vs tracked). An interrupted window starts over. A failure
after seeding but before first output discards the unpublished epoch.
Acquisition still requires ordinary heading selection, positive health,
and a fresh nonhistorical aid. No score write, fallback, change to MAX
tracking after first output, or change to Commander arming checks.
This pre-scan window is a KTY adaptation, not MAX motion-assisted yaw.
Check kty_estimator status for the last startup reason, measured/filtered
mG, slot, startup health and discarded epochs. These are not live heading
certification. Persistent low field is not a software-recoverable condition.

H743-v2 multicopter
bench startup invokes -b, publishing KTY navigation with fresh magnetic aid.
Vehicle outputs (H743 -b and SITL -v) use the existing NavigationCycle, calibrated vehicle_air_data,
and qualified PVT for horizontal positioning. Local Z uses relative changes, not
raw MSL. Either a valid barometer (slot 4) or an eligible XYZ PVT
(slot 6/7) can initiate capture, continue or return independently. A
new slot aligns to the current local Up estimate (zero on cold start).
Only a new paired XYZ report can establish its offset, never a cached
report. Receiver eligibility, age and epoch checks remain in force.
The spread check for
initial capture stays in VerticalSelection. A rejected pressure sample
(including a same-session step >2 m) never advances the accepted timestamp
or resets the vertical bank. Expiry (>250 ms), a gap, device or calibration
change retires the barometer slot, not an independent active Z source.
The first replacement pressure sample sets a local offset, not a correction;
another valid sample and normal observer eligibility are still required.
baro_resets counts pressure slot resets, not loss of vertical navigation.
With no eligible wide Z, withdraw Z and VZ and require cold recapture.
GPS is not needed for Z.
MSL metadata still needs a separate qualified GNSS altitude anchor. Horizontal uncertainty uses the receiver
accuracy and innovation with antenna offset/velocity correction. No new
gains, estimator, selector, simulated measurement or sensor drivers. See Tools/kty/N10.md.
Do not fly. Keep the native land detector. Accept only the selected device pair;
restart on broken continuity, gyro faults, calibration or source changes.
Bounded acceleration clipping skips the contaminated and shared-endpoint
windows without claiming new measurements. A finite acceleration clip after a clean, published attitude in the
same epoch starts an independent quarantine. The count limit still applies
to unfinished or unconfirmed recovery; the contaminated windows and
their common endpoints remain unusable. The control clock
independently enforces progress. A cached magnetometer sample stays at
its sampled orientation, not the current gyro angle; expiry is unchanged.
On asynchronous paired IMUs weight the net acceleration by its integration
window on the gyro time base. Synchronous windows retain the same math.

Run test/smoke.py from scratch with the native Gazebo environment and instance
7 free. It checks isolation, not accuracy. Only the evaluator may read Gazebo
ground truth. No simulator truth or estimator output is an input to KTY.

The inertial front end uses independent gyro and rotated specific-force TD4
states in SI units. KTY_ACC_TD4P maps to MS_AccTD4P (0.5 by default); the
0.01..2 limits and dt*p < 1 acceptance margin are local diagnostic constraints.
Only acceleration uses 30x for its first 3000 consecutive samples. A new epoch
restarts acquisition. This is not an alignment flag, bias or gravity correction.

On nominal gain, compute a one-shot gravity tilt candidate. The 0.9..1.1 g
sanity window is local, not a MAX motion detector. Only diagnostic output;
yaw is unresolved. The smoke test compares body down vectors, not headings.

After acquisition the diagnostic alignment is tracked separately from the
gyro frame. KTY_ACC_CORR_P and KTY_ACC_ERR_MAX use MAX defaults; the ranges
are local guards. The pure-acceleration diagnostic uses MAX error-rate
and magnitude envelopes. Score the gyro-relative Acc_Mid before alignment
(MS_Attitude 0x1aac); only the P/I residual uses the corrected vector
(0x3230). Feeding that residual into the score would measure changes
caused by the correction itself. With no aiding candidate, positive health weights
the direct increment. Before the first positive score beyond five seconds
the nonpositive-score weight is 0.5; after latching, it is zero. PX4 clipping
rejects the sample and, like other discontinuities, restarts the entire epoch.
This local reset is stricter than the MAX gyro error timer alone.

KTY_ACC_CORR_I (0.01) accumulates a ground-only body-axis estimate from
the weighted increment below 1 deg/s filtered gyro magnitude. Only the next
KTY gyro propagation subtracts it. Gyro TD4 uses the uncorrected input.
No sensor calibration, published bias or navigation output. This does not
implement flight-state selection or the position-aided branch.

AccVel TD4 tracks changes of gyro-relative specific force (m/s^3), not velocity.
After acquisition, the combined IMU supplies successive rotated samples and
the acceleration interval. Bias increments correct only the value state via
the body-frame cross product.
Body-frame change bounds and the bounds of their combined width contract
at 0.5 * dt. Diagnostics are in cm/s^3, not an extra correction multiplier.
After 3000 fast samples, wait for a valid local tilt seed. Clear acceleration
derivatives and resume nominal TD4 on that sample (MAX phase 20000).
Do not advance by elapsed frames to heading initialization or ready.
Transfer alignment and heading readiness are not implemented.

Magnetic diagnostics use the native selected calibrated FRD field, not a second
offset calibration. The integral rotation precedes TD4 at acceleration cadence;
the tilt correction follows it. KTY_MAG_TD4P maps MS_MagTD4P (default 0.5;
bounds are local). Reset on source/calibration change, IMU restart, invalid
input or age >2 s. The held sample is for tracking only, not a heading validity
claim. No external sensor transform or feedback into navigation. Missing magnetometer data must not invalidate tilt.

After tilt alignment, a magnetic yaw seed is captured per tracker epoch. The NED candidate is left-multiplied only for diagnostics. The initial
field score is not a readiness flag. The horizontal floor (1e-6 G) is a local
degeneracy guard. No declination compensation, INS_FIXED path or navigation publication. Compare magnetic and geographic yaw separately.

The per-slot magnetic score tracks the wrapped yaw-rate envelope and field
strength rate after seeding. It is signed and can be strongly negative at
startup. This is not the initial 50/-100 score or an estimator status.
The single selected input uses the missing-slot baseline at each new seed.
For one selected magnetometer and no other source, a score above 0.4 captures
the current residual as offset. A positive score retains the source; a
nonpositive score freezes the diagnostic correction. Reacquisition captures
a fresh offset so it cannot recover prior drift instantaneously. A new
sensor epoch instead requires a fresh seed. Feedback changes the diagnostic
yaw and its residual history only, not the underlying gravity or bias loop.
The live heading selector receives only calibrated magnetic fields. A positive
magnetic candidate permits retaining a nonnegative current source. Otherwise
acquire the earliest highest magnetic score strictly above 0.4 or deselect.
Offset capture is for tracking, not first-time absolute heading alignment.
No heading bias feedback or readiness claim.

Manual start -d allocates a 1500-entry gyro integral history for a GPS
delay probe; normal start does not allocate it. Each entry stores the actual
KTY float quaternion and IMU sample timestamp (24 bytes). Every second
accepted IMU integral writes a slot. A new IMU epoch discards all coverage.
The diagnostic uses the MAX GPS default 0.1 s and the latest integrated
sample interval as a rate proxy, not a hardware rate or measured latency.
Logs include both timestamps to expose timing differences. No interpolation,
identity substitution, or use of a saturated delay as valid coverage.
No navigation feedback.

Host selector regression from this directory:
`c++ -std=c++17 test/heading_selection.cpp -o /tmp/kty-heading && /tmp/kty-heading`

### Heading input scope

The product has no GNSS baseline transport, receiver-pair binding or
dual-antenna heading input. Reference-only math fixtures do not enable
a driver or supply live heading.

### Magnetic role bindings (supersedes single-field input notes)

Use native calibrated vehicle_magnetometer publications, never sensor_mag
raw values or estimator-derived heading. SENS_MAG_MODE=0 exposes up to
four instances. KTY_MAG0_ID / KTY_MAG1_ID / KTY_MAG2_ID map physical
devices to MAX INS, external and internal roles. These installation roles
cannot be inferred from publication order or the PX4 primary vote.
Bind ordinary magnetic devices only. The MAX SLAM flag is set by a distinct
registration API, not implied by slot 0. No SLAM provider is connected.

In primary-only mode (1), KTY only sees PX4's primary publication. All
zero IDs preserve the single-field diagnostic slot 0 (not an INS claim).
At most one explicit binding is allowed in this mode. In multi mode (0)
all zero IDs request automatic assignment: one PX4 external device to
slot 1 and one internal device to slot 2. Classification uses the native
bus metadata, not CAL index, publication order or message priority. A
second matching device makes that role ambiguous. No INS role is guessed.
Nonzero bindings take precedence as a set: zero slots remain unused and
a missing device is never silently replaced. Duplicate IDs fail startup.

Physical sources require a unique enabled CAL_MAG record. A simulated
MAGSIM device on a simulation target may have no physical calibration.
An invalid, disabled or changed mapping is not reusable via cached data.
The simulated exemption cannot replace a removed CAL in the same run.
After contention, require a new observation. After a mount, level, ID or
enable-state change, require notification on verified disarmed ground
after two native status cycles following observed disarm. If the change
raced disarm or ground evidence was lost, another grounded notification
is necessary. Allow the native one-second parameter subscription interval
and discard the first subsequent publication (possible mixed average).
Drain all instances together. An orderly estimator-only stop preserves
configuration and pending rechecks, not observations or ground authority.
This is a sequencing precaution, not an applied-rotation acknowledgement.
Merged notifications can conceal a transient mount change; do not commission
with concurrent or rapidly reversing changes. Verify actual orientation.
Changes to configured role IDs or SENS_MAG_MODE still require reboot;
a live mode mismatch invalidates consumption until restored. PX4
applies field calibration and mounting. Calibration counters and changed
device identities reset the per-device tracker; check physical orientation
independently. No parameter notification is proof of the physical mounting.

During vehicle initialization, a bad first candidate may be replaced on
verified ground only. A replacement cannot inherit the previous stable
interval. The selected initial field need not be the later aid winner.
After prior arming or an IMU restart the system must confirm disarmed rest
until the first successful public attitude publication of that epoch.
Diagnostics without the vehicle gate still use MAX's one-time scan.
Withhold heading attitude logs until magnetic seed.
This is distinct from MAX early ground realignment, which still needs its
own controller flight state. An IMU epoch reset reopens the scan.

MAX external projection applies the sensor mounting and level rotation
before the gyro integral. PX4 VehicleMagnetometer supplies a calibrated FRD
vector with mounting and level adjustment already applied. Do not rotate
it through the installation twice. Matching coordinate conventions does
not establish equivalent physical calibration on an unmeasured airframe.

### Tilt correction arithmetic

The live pure-acceleration diagnostic retains its original rotation cap and
uses that same increment for bias. TiltCorrection.hpp also contains the
position-aided candidate, tested separately, not wired to a sensor or publisher.
PX4 matrix supplies rotations, but the two-vector quaternion constructor does
not implement the MAX projection, antiparallel convention or separate caps.
The aided input contract is MAX Z-up in cm/s², not raw FRD SI samples. Project
onto the gravity-error direction unless it vanishes. Before proportional
scaling use 1.2 times MS_AccErrMax for attitude and MS_GyrErrMax (default
0.1 rad) independently for the bias input. Neither limit changes the gyro
rate gate. Input selection, frame conversion, flight state and health gating
belong to the caller. No new runtime parameter until the aided path is wired.

### Independent raw position input

Only the standalone kty_n10 driver publishes kty_gnss_pvt. It provides the
native integer observations, time of week, flags and a session ID missing
from sensor_gps. Invalid fixes are marked with zero fix_type and flags.
Match device ID and session epoch. More than 2 s without a checksummed PVT or magnetic frame, a reported serial error or driver exit
ends a reporting session (has_pvt=false). Repeated iTOW can keep the link alive, not the position. Consumers must still enforce
freshness and session changes if the end marker is missed.

KTY_PVT_STD_ID binds one N10 device. KTY H743 defaults to -1, resolving
the configured KTY_N10_CFG UART once at startup. Zero still disables
hardware input. Positive IDs are explicit, with no automatic substitution.
A missing or unassigned UART supplies no observations. The
profile uses standard ground accuracy limits on every target (3500 mm).
Flight-state sampling on SITL is diagnostic only. No simulator-only
retention threshold, substitute control authority or landing decision.
On physical AC62 N10 the receiver follows M10 trust floors (cm):
XY 150, ordinary Z 150 and precise Z as reported. Do not force the
primary slot: MAX selection and hysteresis use both trust and residuals.
Baro trust/long trust remain 300/50. Fresh timestamps do not by
themselves detect frozen readings when no independent source exists.
A malformed vertical component retires the KTY Z seed and integration
without erasing a valid XY fix. KTY raw fix flags describe XY eligibility;
check vertical fields separately. The public sensor_gps full-fix and
velocity validity contract has not changed.
Read valid separately from xyz: the latter is the requested dimension,
not fix availability. Trust distances are cm, velocities ENU cm/s.
No height is integrated before the first vertical seed; the original
drivers leave that initial value undefined. IMU restart, session change
and PVT gaps over two seconds restart acquisition. The bounded input
queue cannot reconstruct lost samples. No position output or correction.

The PVT map probe is per receiver and assumes zero antenna offset. MAX
uses a 637139300 cm radius and the cosine of the current latitude, not
PX4 geo's azimuthal equidistant projection. XY is relative to the first
available fix; Z is not rebased and is usable only for valid XYZ. Short
quality losses hold the origin, but an N10 rejection (zero fix type), timeout, session change, IMU restart or
out-of-range coordinates clear it. MAX repeats the latitude check in
place of a longitude check; KTY rejects malformed coordinates instead.
The target delay is the MAX GPS default (0.1 s), plus half the PVT receipt interval. This
does not apply a time shift, smooth the delay or compensate a lever arm.

### Nonzero PVT lever probe (-d only)

KTY_PVT_STD_X/Y/Z are physical IMU-to-antenna
offsets in FLU centimetres. Device ID alone cannot supply
this information. Zero disables the extra probe. PX4 already rotates
the IMU to FRD; no second mounting rotation is applied. The raw map and
receiver altitude integration remain independent of this diagnostic.
Only use corrected Z for valid XYZ. No feedback or navigation publication.

Registration in MAX reads the current integral. KTY may start later,
so the first observed pose seeds the offset instead of fabricating
a registration pose. Use the last half-rate gyro write at or before
PVT receipt and the preceding completed tilt/heading correction. Skip
older packets without a matching correction; reseed on detected queue
gaps, epoch changes or lost history. A fix-invalid PVT still updates the
previous offset. The signed offset change affects velocity only above
100 microseconds. This does not establish equivalence of task scheduling.

### PVT acceleration tracking (-d, diagnostics only)

The bound N10 input uses fixed storage and the shared
KTY_ACC_TD4P. This is not PX4 IMU selection or GNSS blending. Raw ENU
velocity (cm/s), or lever-corrected velocity when configured, is sampled
at the accepted acceleration tick. Three changed PVT stamps warm the
tracker after registration. Subsequent duplicates supply zero acceleration
but keep stepping the filter. A new velocity impulse uses inverse IMU
dt, not inverse PVT dt. For three seconds after warmup the gain is 3x.
Group 0 is warming or absent; 2 is XY; 3 is XYZ. None implies health.
The delay state follows the target with coefficient 0.1 * IMU dt.
Loss, type/session changes, detected queue skips and IMU restart discard
track state. No scoring, selection or position-aided attitude feedback here.

### Position candidate scores (diagnostic only)

Only -d with a bound PVT input allocates the shared 1500 x 3 double
Acc_Mid ring (36,000 bytes plus cursors). The half-rate gyro ring and
PX4 8-bit timestamped ring cannot hold the required full-rate sequence.
Write after the aligned acceleration TD4 update, before tilt correction.
The initial gyro-relative FRD basis is flipped to Z-up and converted
from m/s² to cm/s². Read by the current integrated acceleration interval,
not PVT rate. MAX zero prefill and saturation are reproduced for scoring;
covered is false if requested history is missing or beyond capacity.
IMU restart invalidates history without clearing the whole buffer.

Per-slot magnitude bounds seed for 3 s and relax at 0.8 * dt. Only
strictly after 7.5 s from the final warmup change is mature set. The
score uses the magnitude difference and its envelope width; angular
derivative bounds are tracked separately. A positive score alone is
not a validity decision. No candidate selection or attitude feedback.

### Diagnostic position arbitration

PVT choice reports MAX current_pos_sensor, not a heading source or an
instruction to use the candidate. -1 means pure acceleration. The N10 occupies MAX GPS1 index 6, independent of uORB instance. KTY only presents mature tracks with covered history
and finite scores. IMU restart clears selection. The order is XYZ, XY,
Z; a positive peer of the same dimension does not displace a positive
current source. Equal group scores retain the first in sensor order
when choosing anew. A negative prior with no positive challenger can
still select a nonpositive position winner. Always check the score.
PX4 sensor_selection does not implement this dimension-based decision.
The pure attitude update and its latch remain unchanged.

The -d PVT gate reports the selected candidate's diagnostic correction
weight. A positive score passes through and sets a sticky latch strictly
after five seconds. A nonpositive score gives 0.5 before latching and
skips correction afterwards. The selected latch survives source switches
and resets on a new IMU epoch. Elapsed IMU epoch time is a proxy for
MAX IErrTime, not a replica of every gyro fault. The separate pure
latch remains the only one driving tilt. Optional external INS transfer
alignment is not implied by PVT fixes and is not enabled.

PVT aided reports single-step norms (rad, rad, rad/s) on the pre-update
snapshot, not accumulated corrections. Requires a selected position slot,
positive weight and covered delay. Acc_Mid is already FLU in cm/s², TD4
is ENU in cm/s². Convert continuous correction including tilt as E*C*F⁻¹
and absolute heading as E*H*E⁻¹. Convert the independently limited bias
input back to NED before inverse rotation into FRD (ground factor only).
KTY_GYR_ERR_MAX mirrors MS_GyrErrMax. In -d mode no write to attitude or gyro bias.
PVT aided fields: sample timestamp (us), active, residual norm, step norm, bias increment norm.

Manual ground diagnostic: start -f instead of -d with a configured PVT
receiver. Uses the selected latch for both branches. A covered position
step replaces pure tilt, rotates back through continuous heading, and
updates alignment, gyro bias and the current force derivative filter.
PVT feedback logs sample time, cumulative aided updates since IMU reset
and bias norm (rad/s). This is not a position/velocity estimate. No uORB
navigation output. High-rate heading equivalence remains unresolved.

INS preview (-f only) reports sample us, group, ENU position cm and velocity
cm/s from zero, with diagnostic feedback. MS_Position 0x17fa–18ae
uses current acceleration for displacement and trapezoidal velocity.
No PX4 platform helper implements that mixed rule with independent XY/Z
resets. Use calibrated vehicle_imu and matrix; assume zero extra MAX
vertical body offset. Group is input coverage from valid PVT and seeded heading,
not MAX position health. Disabled axes reset;
loss of tilt or IMU restart clears prediction. Drift is expected. Never
use this preview for control or as a global fix.

INS error (-f) reports sample us, receiver slot, covered dimension, history
us and norms of raw position error (cm), TD4 position error (cm) and TD4
velocity error (cm/s). Reuses PX4 static TimestampedRingBuffer, allocating
only at diagnostic startup. MS_Position reads before writing every tenth
tick, adds one older sample for phases 0..4, and differences sensor minus
historical position at IMU rate. Use the startup snapshot (default 7) for all four
filter poles. Refuse uncovered history rather than reuse stale data.
Both receivers project into the first eligible fix's local XY and first
eligible XYZ height datum before lever correction. Total loss discards
the datum; XY/XYZ changes retain only the horizontal origin. This is
not a persistent global reference.

INS sources (-f) reports time, XY and Z correction slots (6/7, -1 absent).
PVT uses the scored branch (MS_Position 0x3e88–3f30). Each axis group
acquires after one second below its spread limit. Competing sources
must improve cost by more than max(25, 30% of current). The XY velocity
filter and Z position derivative feed different decaying extrema. No
tilt winner, tilt score or attitude-aid warmup gates navigation selection.
A vertical-only loss preserves horizontal history. A missing source
stops that correction; prediction coverage alone does not mean validity.

INS writes counts corrected ticks since total reset. In -f only, use MS_Main slots
12–15 startup values and the full-weight small-error branch. Integrate the
selected position TD4 rate, correct current state, backfill the ten-tick
history, and adjust both channels before storing. The 100 cm envelope
is the minimum branch, not adaptive stabilization. Complete MAX health reporting,
initial velocity alignment, gain scheduling, vertical bias learning
and in-run parameter changes are not yet reproduced. No navigation
publication or control authority.

Only -f reads the navigation profile, once at startup. Status prints
MS_OFFSET order: KTY_XY_POS_FIL, KTY_Z_POS_FIL, KTY_XY_VEL_FIL,
KTY_Z_VEL_FIL, KTY_Z_S_KP, KTY_Z_V_KP, KTY_XY_S_KP, KTY_XY_V_KP.
These are algorithm reference values for comparing MAX configurations,
not settings inferred from airframe geometry or required pilot tuning.
KTY diagnostic guards (not MAX limits): poles 0.1..9 keep dt*p < 1
through the 100 ms input ceiling; correction gains 0..5 bound the
per-tick proportional factor to 0.5. Invalid profiles reject startup.
The residual history compensation uses each axis's position pole.

SITL only: start -n with the same bindings as -f to exercise the native
estimator_attitude, estimator_local_position, estimator_global_position
and estimator_odometry aliases without an estimator selector. No vehicle
outputs, automatic launch, commander health or heading control approval.
The native message schemas avoid a parallel KTY transport. No other mode
publishes these aliases. H743 does not compile this probe.

First acquire a selected positive-health heading. During correction
dropout the diagnostic aliases may continue gyro propagation with fresh
IMU samples for at most 15 s from the last eligible selected scan. This
KTY instrumentation ceiling is not a MAX parameter or a claim of usable
control heading. Nonpositive/invalid health, IMU restart or prediction
reset requires reacquisition. Consumers must check age; heading remains
unapproved for control. One IMU sample time and one publish time per
set. Positions and velocities use NED metres and m/s from MAX ENU cm.
Axis flags require an acquired correction source and datum; they indicate
diagnostic availability, not accuracy or flight readiness. Invalid local
fields retain their last value for delta computation; check flags. Invalid
odometry axes and unavailable accuracies are NaN. Restored axes increment
reset counters and report changes since the last valid output. The global
projection inverts the KTY current-latitude map, not the PX4 map projection.
Heading alignment to true north and global accuracy remain unqualified.

The SITL probe independently withholds XY, Z, VXY and VZ if their
respective startup gain is zero (open-loop ablation). This is a KTY
transport guard, not a MAX threshold. ax/ay/az and z_deriv difference
consecutive corrected outputs over IMU sample time, including feedback;
they are not raw IMU or filtered control inputs. First samples and
reacquisitions have no derivative. MAX arbitration costs, residual
envelopes and receiver accuracy are not state error standard deviations;
eph/epv/evh/evv remain unknown outside the -v experiment below.

SITL only: start -g instead of -n for the stock gz_x500 NavSat sensor.
Leave the PVT ID and the standard arm zero. Reads sensor_gps instance
0 with the gz_bridge simulation device ID, after the bridge noise model.
This identifies a simulated device, not cryptographic publisher identity;
run only the native bridge. No raw PVT fallback or synthetic hardware publication.
Convert metres and NED m/s to integer mm and mm/s, degrees to E7. Only
ordinary autonomous 3D is representable here; use eph/epv as simulated
receiver accuracies, not state covariance. Use IMU epoch as the session
boundary (no driver epoch); reject malformed samples and expire silence.
Reuse the standard ground Receiver, including five satellites and >3 s
acquisition. No flight-state substitution, RTK, true north guarantee or
vehicle publication. The native bridge remains unmodified.

### Commander integration probe (SITL only)
The -n/-g diagnostics above do not describe the publication path.
-v uses NavigationCycle with the baro datum and selected PVT like -b.
KTY SITL startup selects -v with the native gz_x500 model. The estimator
uses primary kty_imu history, the simulation sensor data and heading checks;
the legacy STOP/FLIGHT switches are not read. Historical replay samples
are not live vehicle publications. See the KTY startup README.

Public velocity validity is given by v_xy_valid and v_z_valid. Unavailable
or nonrepresentable components have finite zero placeholders on the public
copy only, not in filter state, reset history or controller input. Withhold
new vehicle_global_position publications when velocity or heading is unusable.
A previously queued global report can still be paired with a newer local
report by PX4. The native MAVLink position messages cannot transmit these
individual validity flags; zero on the wire is not proof of zero motion.

### Product heading continuity (all KTY targets)

Qualified IMU/PVT motion corrections restore MAX yaw health using their
existing weight (MS_AttitudeHeading +1afe..1b40); magnetic re-selection
alone does not reset health. This does not update last magnetic aid time,
bypass age checks or replace missing magnetic observations.

A fresh, selected, seeded, positive-health magnetic source is required for
initial acquisition. The public heading flag reports current aid, not just
a propagated quaternion. No historical tuple or repeated timestamp renews
aid age. After acquisition, heading dropout alone does not reset attitude
or Z. The existing 15 s propagation ceiling (KTY, not MAX) bounds horizontal
navigation from the last accepted magnetic measurement; loss of positive
heading health also invalidates XY. PX4 consumes horizontal validity flags,
not an invented arming condition. Startup, resets and invalid attitude never
synthesize an estimate. Magnetic tracker cache is distinct from current aid.

### N10 and magnetic roles (bench commissioning, not flight clearance)
The UART publishes sensor_mag in both modes. Check priority and calibration
before use: an enabled external device can win single-source voting. The N10
status command prints the UART-specific magnetic ID, not the GPS ID. The AC62
01/50 wire conversion is the MAX convention (negative axes, .003 G/count);
verify polarity, axes and strength against a known field before use. The
timestamp is receiver read time, not an on-wire acquisition time. Equal vectors
continue to publish, at most once per read. Single-source voting checks health;
multi-mode publication does not require a healthy voter result. A buffered
short frame uncovered late inside a broken PVT packet is not used. Magnetic
frames do not extend the 250 ms positioning freshness window.

On an isolated disarmed bench, use SENS_MAG_MODE=0 and bind KTY_MAG0_ID
to the calibrated onboard device and KTY_MAG1_ID to the N10 magnetic device.
Leave unused roles at zero. With all IDs zero, see automatic mapping above.
Reboot between commissioning stages. PX4 sensor_mag and CAL_MAG handle
calibration and body mounting; confirm the external ROT physically, do not
apply another board rotation. Native calibration can disable internal mags
when an external mag exists: verify both calibrations, priorities and actual
vehicle_magnetometer streams after reboot. A disabled, ambiguous, missing
or changed external mounting must not be forced into service. Do not change
mounts/calibration in flight. Verify all orientations, power interference
and failover on a bench. Never assume dual redundancy from installation.

kty_mag_status (2 Hz plus sampled transitions) is independent of debug_array.
Merge "kty_mag_status 0 0" into existing logger profiles; startup does not
overwrite user profiles. See KtyMagStatus.msg for reasons and timestamps.
Stale (>250 ms) measurements drop out of scoring; short gaps freeze tracker
history for up to 2 s, not the authorization to aid heading. The original
cold-start seed order is unchanged: a bad first field can still block
startup. A snapshot is not a complete event history.
Use debug_array id 743 for KTY_ESO/HITL:
when 25=0 and 26=-1, 27..34 are height mode, reference cm and cm/s,
controller velocity and acceleration, throttle, guidance and error. First
fault always takes precedence. Filter the array by ID before differencing.
QGC plain STATUSTEXT supplements Commander events: sustained aid loss,
actual failsafe exit from pilot position to altitude or descend, stable
recovery. These messages do not change control or navigation validity.

While a new report waits for gyro history, the tracker takes one ordinary
hold step on the last accepted inertial vector if that sample is still
fresh. The pending vector is not fused and cannot renew the accepted
stamp. Once history covers the new sample, its own rotation is applied.
This does not compensate for unknown sensor-to-UART delay.

For slot 1, score_ticks counts scoring calls, wait_ticks the subset with
a fresh prior observation and a pending history lookup, wait_expansions
positive expansions in that subset, and wait_losses transitions from slot
1 to no source in that subset. These counts reset on report, not on a
source switch. A lost report loses its window. peak_* fields freeze at
the strongest retained positive expansion: accepted, pending (0 if none)
and latest gyro-history stamps, before/after angular envelopes, score and
source IDs. A pending lookup can also indicate a hole, not just a late
history write. Group by peak_sample, not by the later publication timestamp.
No snapshot implies causal attribution or a new navigation validity rule.
