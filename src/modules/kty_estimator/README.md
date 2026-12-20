# kty_estimator: IMU diagnostics and bench navigation

The KTY targets exclude EKF2, ATT and LPE. No fallback.
KTY builds also exclude estimator bias/selector inputs to vehicle acceleration
and angular velocity, and estimator fault feedback to vehicle air data. The
estimator-dependent relative and GNSS barometer autocalibration paths are not
built for KTY, regardless of SENS_BAR_AUTOCAL. Native sensor voting and stored
sensor calibrations remain; verify their provenance before bench use.

H743-v2 multicopter
bench startup invokes -b, publishing KTY navigation with fresh magnetic aid.
H743 -b uses the existing NavigationCycle, calibrated vehicle_air_data,
and qualified PVT for horizontal positioning. Z is relative to the initial
barometric sample, not MSL. Require increasing device-bound samples, valid
pressure and current correction from the acquired wide Z source (slot 4).
The spread check for initial capture stays in VerticalSelection. The separate
offset stability flag does not revoke an already selected wide source.
Reset on sample age >250 ms, device/calibration change or a >2 m single-step
discontinuity.
Reacquisition establishes a new local Z datum. GPS is not needed for Z.
MSL metadata needs an actual qualified GNSS altitude anchor; it is not
a source of local Z corrections. Horizontal uncertainty uses the receiver
accuracy and innovation with antenna offset/velocity correction. No new
gains, estimator, selector, simulated measurement or sensor drivers. See Tools/kty/N10.md.
Do not fly. Keep the native land detector. Accept only the selected device pair;
restart gyro-only relative rotation on gaps, clipping, calibration or source changes.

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
For one selected magnetometer and no DAO, a score above 0.4 captures
the current residual as offset. A positive score retains the source; a
nonpositive score freezes the diagnostic correction. Reacquisition captures
a fresh offset so it cannot recover prior drift instantaneously. A new
sensor epoch instead requires a fresh seed. Feedback changes the diagnostic
yaw and its residual history only, not the underlying gravity or bias loop.
The tracking selector accepts three magnetic and two dual-antenna scores.
Slot 0 uses the selected calibrated field. Slots 3 and 4 require configured receivers. Missing slots are unavailable.
A positive DAO takes precedence over magnetometers; retain a nonnegative
current DAO, otherwise pick the first positive DAO. Without one, a positive
magnetic candidate permits retaining a nonnegative current source. Otherwise
acquire the earliest highest magnetic score strictly above 0.4 or deselect.
Offset capture is for tracking, not first-time absolute heading alignment.
No heading bias feedback or readiness claim.

Manual start -d allocates a 1500-entry gyro integral history for a DAO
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

### UBX baseline transport (diagnostic only)

KTY builds apply a hash-guarded patch to a **build-directory output**, not to
the GPSDrivers checkout. Requires the host patch utility. The same native UBX
parser verifies checksums and lengths and emits normal GPS topics unchanged.
The additional hooks capture NAV-PVT and RELPOSNED before conversion. Recheck
both insertion points, raw units and message layouts on dependency updates.
This overlay can be removed when a typed upstream callback exists.

The standard relative topic combines integer cm with HP parts, and the GPS fix
enum loses the original PVT flags. GPS dump is a chunked log, not a decoded
stream. KtyGnssBaseline therefore publishes a single latest-value snapshot per
relative packet with the most recently accepted PVT from that receiver. Neither
time-of-week nor receipt time is a latency-corrected measurement timestamp.
PVT may be absent or stale. Stopping reception or requesting a reset invalidates
the cache even if reset fails. Consumers must check device, receiver epoch,
has_relative, PVT age, observation age and antenna geometry independently.
A lost end notification must not preserve validity. No driver-level fusion.

### Dual receiver input probe (supersedes the no-subscription note above)

Only start -d with a configured KTY_DAO1_ID or KTY_DAO2_ID consumes
the two GPS driver instances. Match the actual device IDs, never infer
mounting from advertisement order. Duplicate bindings fail startup.
X/Y/Z are physical forward/left/up cm (minimum vector length 10 cm);
DLY is receiver latency in seconds for a history coverage probe, not
a gain. Neither the installation nor latency is encoded in RELPOSNED.
Zero IDs leave the probe disabled. Negative delays are rejected.
The ordinary GPS fix enum cannot reproduce MAX's raw PVT bit test.

Validity is for baseline input only. Invalid fixes do not refresh a
held sample for 2 s; availability independently expires after 1.5 s.
PVT silence over 2 s clears state. The snapshot only exposes PVT on
relative updates; it is not a separate PVT heartbeat. Local receipt
times govern expiry. End notifications retire the receiver epoch.
See the shared diagnostic below for heading correction.
Run: c++ -std=c++17 test/dao_input.cpp -o /tmp/kty-dao && /tmp/kty-dao

### Timing probes

After the first REL, PVT-only events republish the last pair with only
latest_pvt_timestamp advanced. timestamp remains REL receipt, pvt_timestamp
and fix fields stay paired to that REL. Thus a coalesced notification still
carries the original fix, not a retroactive upgrade. No pre-REL heartbeat.
The PVT timeout now uses this separate clock; REL expiry is unchanged.

DAO time logs show latest PVT, last written baseline, MAX fixed-delay
history and an independent receipt-minus-delay comparison in local us.
The latter rounds the delay to microseconds and picks the preceding or
equal half-rate sample within coverage. Zero means unavailable. This is
a diagnostic, not a replacement for MAX indexing or a GNSS time solution.

### Shared tracking diagnostic

The selected calibrated magnetometer (slot 0) and two optional receivers
(slots 3 and 4, start -d) use one selector and one correction frame.
PX4 relative heading alone cannot encode the FLU lever arm, length error,
delayed projection or MAX derivative state. Convert FLU cm to FRD once.
Each eligible tilt tick evaluates even a held baseline against advancing
fixed-delay history. Invalid geometry, history or availability resets that
tracker. A new IMU epoch clears all heading factors.

Initial magnetic yaw seeds correction once. The initial field scan is one-shot,
even if no calibrated field is available. First ordinary DAO acquisition
sets a separate absolute heading. It is excluded from heading-source
residuals but enters the inverse rotation of the ENU position reference.
On eligible ticks the heading update uses pre-step tilt and precedes
position arbitration and tilt correction (MS_Attitude 0x2cc4). Thus the
first DAO alignment is visible to the aided diagnostic on that same tick.
The local acceleration window still gates heading. Position corrections
are not applied to the running attitude.
Subsequent switches retain absolute alignment and capture a tracking
offset. A correction shifts the magnetic angle history and rotates the
horizontal TD4 values of valid DAO slots, not their derivatives.
The shared heading attitude log is normalized FRD/NED wxyz. Magnetic
comparison logs stop after the first DAO alignment. Health is only the
seed, first DAO and no-source tracking branch, not a readiness flag.
No early realignment, SLAM, fixed INS or navigation publication.

### Magnetic role bindings (supersedes single-field input notes)

Use native calibrated vehicle_magnetometer publications, never sensor_mag
raw values or estimator-derived heading. SENS_MAG_MODE=0 exposes up to
four instances. KTY_MAG0_ID / KTY_MAG1_ID / KTY_MAG2_ID map physical
devices to MAX INS, external and internal roles. These installation roles
cannot be inferred from publication order or the PX4 primary vote.
Bind ordinary magnetic devices only. The MAX SLAM flag is set by a distinct
registration API, not implied by slot 0. No SLAM provider is connected.

Default primary-only mode (1) with all IDs zero keeps the single-field
diagnostic on slot 0, not a claim that its sensor is an INS. Primary-only
mode accepts at most one explicit ID. All-instance mode requires at least
one binding. Duplicate configured IDs fail startup. No fallback for a
missing binding. Ambiguous simultaneous reports for a bound ID invalidate
that slot until unique. A calibration change resets only the affected TD4
and score. The first scan uses slot order; initial ID changes
on first ordinary DAO alignment. Re-acquisition never assumes on-ground
state for boot-window realignment. No navigation outputs.

The heading scan ends on the first eligible tilt update. A missing field
leaves initial ID -1 and does not block relative tracking. A later magnetic
source may score and be selected, but cannot directly seed absolute yaw.
Withhold heading attitude logs until magnetic seed or ordinary DAO alignment.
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

KTY builds also publish `kty_gnss_pvt` from the existing checked UBX hook.
`sensor_gps` can replace the PVT position/accuracy with HPPOSLLH and
converts units and fix flags; the DAO snapshot intentionally freezes
the fix paired with RELPOSNED. Neither represents the PVT stream needed
by MAX. Match device ID and session epoch, not topic instance. A PVT
with no fix is still a sample; session end publishes has_pvt=false even
without RELPOSNED. The queue is bounded; consumers must enforce freshness
and detect session changes even if they missed the end marker. No position
feedback or flight-state inference is enabled by this transport.

In diagnostic mode (-d), KTY_PVT_STD_ID binds the MAX ordinary Ublox
profile and KTY_PVT_MOB_ID the UbloxMobile profile. Both default off.
These are physical roles, not automatic assignments by instance, RTK
status or DAO binding. Duplicate nonzero IDs are rejected. The ordinary
profile uses ground accuracy limits on physical inputs. In SITL -v only,
KtyFlightState supplies the MAX post-allocation airborne flag at the next
GPS read. It only changes retention of an already valid standard receiver
(3500 to 15000 mm inclusive; drv_GPS1_Ublox.cpp:498–505 and
Ctrl_Attitude.cpp:559–563). No mobile or acquisition changes. Only live
STOP allocations publish a nonzero sample; interrupts publish zero.
Missing, out-of-epoch, future or older than one allocation period (2500 us)
defaults to ground. These are transport guards, not MAX tuning parameters.
This numerical state grants no authority and does not replace land_detector.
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
fix losses hold the origin, but timeout, session change, IMU restart or
out-of-range coordinates clear it. MAX repeats the latitude check in
place of a longitude check; KTY rejects malformed coordinates instead.
The target delay is the shared receiver DAO delay if bound, otherwise
the MAX GPS default (0.1 s), plus half the PVT receipt interval. This
does not apply a time shift, smooth the delay or compensate a lever arm.

### Nonzero PVT lever probe (-d only)

KTY_PVT_STD_X/Y/Z and KTY_PVT_MOB_X/Y/Z are physical IMU-to-antenna
offsets in FLU centimetres. Device ID and DAO baseline cannot supply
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

Each bound ordinary/mobile input uses fixed storage and the shared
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
instruction to use the candidate. -1 means pure acceleration. Bound STD
and MOB are assigned the MAX default GPS1/GPS2 indices 6 and 7, not uORB
instance numbers. KTY only presents mature tracks with covered history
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
Leave PVT and DAO IDs and the standard arm zero. Reads sensor_gps instance
0 with the gz_bridge simulation device ID, after the bridge noise model.
This identifies a simulated device, not cryptographic publisher identity;
run only the native bridge. No raw PVT/DAO fallback or synthetic uORB UBX.
Convert metres and NED m/s to integer mm and mm/s, degrees to E7. Only
ordinary autonomous 3D is representable here; use eph/epv as simulated
receiver accuracies, not state covariance. Use IMU epoch as the session
boundary (no driver epoch); reject malformed samples and expire silence.
Reuse the standard ground Receiver, including five satellites and >3 s
acquisition. No flight-state substitution, RTK, true north guarantee or
vehicle publication. The native bridge remains unmodified.

### Commander integration probe (SITL only)
In the gz_x500 PX4_KTY_X500_STOP=1 profile, manually start kty_estimator
with -v instead of -g. It uses the same native simulated GNSS path and
mirrors each estimator message to its vehicle counterpart with no retiming,
selector or second estimator. Only -v advertises vehicle outputs.
STOP does not authorize heading. Both -v SITL profiles report
horizontal error estimates in eph and evh. Add the measured horizontal
disagreement to the noisy receiver accuracy. Extrapolate the selected fix at
constant velocity to the IMU timestamp and include speed accuracy times the
absolute time difference in eph. Reject ages over 250 ms, wrong epochs,
nonzero lever arms and invalid sources. This is a diagnostic proxy, not a
calibrated state standard deviation or a MAX gain. It is not qualified for hardware flight. Vertical uncertainty stays unknown.
Commander checks the actual messages; horizontal validity in KTY does not
imply passing Commander accuracy checks. The STOP profile forces all ESC outputs
to zero and is not for arming or flight. The heading propagation cap remains
a diagnostic policy, not a verified flight timeout.

SITL logs an IMU epoch change after tilt alignment. Sample times, gyro
integration interval and age are in microseconds; generation is the local
uORB subscriber cursor, not a hardware sequence. The compact fields are
old:new sample, g old:new generation, d interval, a age, p pending and
c gyro/accel calibration change bits. A pending restart can
originate on a previous tick, so the new sample alone cannot explain it.
The guard and reset path are unchanged. No extra board logging.

Only gz_x500 STOP with -v uses kty_imu, a 16-deep native uORB queue
of complete integrated vehicle_imu samples from VehicleIMU instance 0.
The platform topic must remain latest-only for control and other readers.
A subscriber-side ring cannot recover samples already overwritten before
its work item runs. No alternative IMU or fallback; selected IDs must match.
At most 16 samples are processed per dispatch. Producer sequence or uORB
generation loss still starts a new epoch. Backlog advances the estimator
with prior aiding data; it neither pulls newer GPS/mag reports nor sends
historical states to control. Only a drained sample at most 2500 us old
may be published. This improves estimator continuity, not control timing:
the controller still rejects skipped cycles, stale data or IMU mismatch.
The 20 ms storage at 800 Hz is not a new actuator lease.

During -v catch-up the navigation bookkeeping and derivatives run at
sample cadence. The suppressed ticks within 2500 us are available only
on a private numerical history topic, never on public navigation or the
live controller callback. See kty_control/README.md for the STOP-only
history consumer. This does not restore any elapsed actuator deadline.


The separate gz_x500 FLIGHT profile also uses -v. It additionally requires
active slot 0 magnetic selection, magnetic initialization and a sample no
older than 250 ms for heading_good_for_control. This indicates relative
heading support in this simulation, not true north or a verified timeout.
KTY control and ESC gates both require it. No ground truth enters either
path. The horizontal accuracy proxy is exercised by SITL Commander; this
is not a calibrated estimator covariance or evidence for real flight.
