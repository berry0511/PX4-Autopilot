# KTY engineering status · 2026-12-24

Candidate only. Reference-mode axis effectiveness is configurable at startup;
defaults and the independent, disabled-by-default voltage schedule are preserved.
See src/modules/kty_control/README.md. Host tests and isolated simulation
are not a propulsion calibration. No authorization for flight or release.

sess141/142 investigation: candidate MAX low-collective RP authority bound
upstream of native allocation and bounded paired accelerometer quarantine.
No stick-based cutoff, no native detector or termination changes. Ground
constraint, free descent, impact recovery and navigation tests pending.
The H743 navigation adapter now admits datum-relative qualified XYZ PVT
after baro capture and accounts for asynchronous force windows. Magnetic
updates retain sample orientation. Dual-rate input unit tests passed;
position, heading and real impact performance remain unqualified.

Independent read-only review of 1afad3cefa found a variable gyro-period
impulse error and magnetic history misses during startup. Pair the previous
half impulse with its own period. Wait for bounded gyro history coverage
before accepting a new magnetic vector; use it consistently at startup.
Host input regressions cover both changes. Retain qualified relative N10
height and XY; direct velocity experiments remain outside the product.
Unresolved: support loss, impact navigation accuracy, source transitions
and physical heading/position hold. No flight or release qualification.

Phase 6 candidate, not flight qualified: published navigation uses NavigationCycle
with baro datum and qualified receiver feedback on all four KTY targets.
XY-only invalidation detaches horizontal control before Commander changes
mode. No change to invalid-Z handling. Ground RP work deferred. Real-world
position, heading, altitude and loss recovery remain unqualified.

XY-only datum changes relock the horizontal target without reinitializing
flight or Z. Observer-only guidance changes cannot consume the pilot lock.
An origin change refreshes ref_timestamp. Verify with dual-rate tests
and isolated recovery/invalidity injection; no change to flight gate.
LAND drops the old XY target even on an observation-only loss; test with a displaced origin.
Exiting LAND into HOLD brakes the last committed descent even after XY invalidation.

sess148: paired clip/tail/clip handling without accepting polluted force,
bracketed magnetic sampling, score and committed pilot diagnostics.
No change to the 100 ms two-clip budget, gyro rejection, original
termination or land detector. Old differential on complete attitude
loss remains a flight blocker. Not for flight.

sess148 motor stop candidate: explicit abandonment of the last public
attitude in this arming, not superseded within a control-progress budget,
latches motor disarmed values in MixingOutput until disarm. Non-motor
failsafes, manual kill, termination and parachute requests remain separate.
No immediate interlock on a silent publisher death without a withdrawal.
Not a measured rotor stop; in-air activation causes loss of lift. Not for flight.

A fresh non-withdrawn attitude is required even on fast re-arm. Explicit
withdrawals include the last pre-arm solution; silent dropout requires
native attitude invalidity plus >1 s of staleness. KTY arming updates
wake automatic output scheduling and DShot prioritizes motor stop over
pending configuration. Physical latency and frame delivery unverified.

KTY motor authority is tied to the Commander arming epoch. Retained finite
allocations older than this arm cannot command more than uniform armed idle.
A latched stop overrides idle; DShot schedules backup stop attempts at 2 ms.
No measured wire latency, rotor feedback or physical qualification.

DShot's 2 ms stop retries only override the one-shot backup with active
motor callbacks. Preserve the periodic fallback timer on callback failure.

sess152: use original coordinates for XY reset detection; preserve only the
published collective across horizontal relock during a live pilot ramp.
Align radial error with the pilot speed span and filter the ENU force
entering disturbance estimation. No release or hardware validation.

CH8 candidate: restore allocator-driven mixer scheduling, bound armed fallback
and keep native zero setpoints fresh under KTY-owned RC kill. RC kill and
latched attitude loss both prioritize repeated DShot STOP over configuration.
No landing override, no change to RC release semantics. Pin timing, ESC
acceptance, RPM, sound and physical stop remain unverified; no flight release.

Follow-up: reject same-arm pre-release motor samples, cancel interrupted
DShot configuration and reject stale actuator/programming requests. A fresh
command can restart motors after RC release while armed. An interrupted ESC
write is not rolled back; inspect the ESC separately before any reuse.

For KTY, inhibit ESC configuration while armed even if demand is zero.
Discard cached actuator-test overrides at stop and release; deny tests
while stopped. Does not suppress fresh flight commands on RC release.

## sess159 local navigation investigation — no flight or hardware qualification
The first admitted site provides a PX4 geomagnetic-table reference. Apply
declination once in the common NED absolute frame, never to the gyro or
per-source magnetic residual. Before initial magnetic seed this is direct;
late changes slew only with fresh disarmed status, at most 1 degree/s.
No in-flight first-fix step. A late or high-dip fix may leave a partially
aligned or magnetic heading; heading aid is NOT true-north certification.
Inspect applied vs model angles. WMM-2020 table epoch 2024.41257 is not a
live survey. This is not MAX's movement-based heading observer.
kty_vertical_status accounts prediction and correction separately, not
a new height estimator. Z response, motion alignment, post-landing torque
and independent physical compass checks remain open. No release.

North reference follow-up: reject native table cells spanning 180 degrees
or more, high dip, missing/stale ground or arming reports. This guard does
not replace the magnetic residual or declare true heading valid. A late
reference can remain incomplete during flight. Vertical diagnostics include
primary/capture/barometer reset counters independent of output qualification.

### 2026-12-24 — post-landing idle candidate (not flight qualified)

Approved policy: after actual liftoff, confirmed native landing, continuing assisted RC descent
(fresh matching channels) or explicit descending AUTO_LAND, low demand and quiet motion for
150 ms, restrict KTY requests to zero torque and thrust for this arming epoch. This is idle,
not motor stop. RC kill, loss-stop and termination retain priority. Reflight requires disarm
and a new arm. A persistent false landing or a bounce after capture cannot be recovered by
reapplying throttle in the same arm. This does not address impacts before landing confirmation.
No hardware deployment. See engineering/reports/land-1224-latch for validation and limitations.
Block new capture on failsafe or substituted navigation. After an observed RC source/count
change, require a subsequent valid manual sample and matching fresh channels. Exception:
short hops with no post-lift free-flight land report will not qualify; an unreported switch
between receivers with the same source identifier is not independently observable.
The landing RC path rejects MAVLink channel overrides and requires a matching receiver
frame at or beyond the end of the dwell. A retained but aging stick cannot close the window.
Simulated receiver transport tests are distinct from unmodified SITL override tests.

Local candidate: single-role PVT / inertial horizontal TD4 derivative
alignment in the absolute navigation frame, separate from magnetic health
and the WMM site correction. Map alignment is not an airframe yaw change.
Loss of coverage freezes learning, not a new heading validity source.
Physical calibration, magnetic interference and flight accuracy unresolved.
No flight qualification.
- Motion follow-up: discard motion history when not flying; rewarm in air. Consume a delayed receiver velocity difference once, at a covering IMU tick. Ground and delayed-PVT boundary checks added. Local software candidate only; no flight clearance.

2026-12-25 · sess162 local candidate, no flight authorization. Match full-rate
motion and AccMid history by bounded timestamp brackets rather than an
accelerometer integration duration. Preserve the prior qualified alignment
for a one-tick PVT delivery inversion, never a newer alignment. Two fully
validated contiguous input tuples may retain horizontal TD state; only the
newest force enters once. No change to control deadlines, pre-braking, motor
parameters, magnetic admission, or the horizontal propagation horizon.
Added timing and source diagnostics. Hardware causality, field interference,
height bias, stick response and first XY dropout still require evidence.
Do not timestamp an alignment from a quarantined tick; only retain completed tilt samples. Reject fallback across reset, quarantine and recovery.

### 2026-12-30 · G87 local experiment, not flight-qualified
A rejected: no change to braking, feedforward, capture or inverse laws.
B: continuous four-channel TIM1 fit feeds R/P/Y/Z ESO prediction only.
Yaw fallback now uses configured lag instead of one tick. Invalid feedback
returns to configuration immediately, with no last-good hold. On 006,
35,838 of 109,686 packets qualified in host replay. 40 dual-rate host
checks passed. In synthetic 800 Hz descent trials, loss during braking
can add 24.31 cm rebound vs paired configured baseline. No flight release.
Pending: model delay ambiguity, fallback transients, independent review,
real-time budget, yaw and actual thrust evidence. See G87/axes evidence.
Build correction: explicit promotion for the bounds check; same numeric comparison.
The model and observer require bit-identical configured float parameters.

### 2026-12-30 · sess009 RPM eligibility candidate
2de14eb51b logged the configured lag throughout ten descent releases.
Both checks had reused an assisted stick condition as an in-flight idle
veto. Separate model eligibility from ground idle; preserve stabilized
low stick, landing, history and invalid-input exclusions. No trajectory,
feedforward, IMU, magnetic threshold or ESC changes. Experimental only:
withdrawal during braking previously increased rebound by up to 24.31 cm
in a single-axis study. Yaw swing and unverified thermal protection remain
open. Require paired fallback, cross-airframe and independent checks before
any qualification. Evidence: flight-1230/after009, task 5183123533b94de08c3a8605bbb6971e.

### 2026-12-30 · paired vertical acceleration (009 continuation)
Assisted height error consumes the vertical ESO's paired up acceleration,
not corrected velocity differences. Same source as a design rule, not
equivalence to the proprietary measurement filter. No new tuning, trajectory,
feedforward, RPM fallback, heading or ESC changes. Test with conflicting
navigation derivative and resets. Research only: switch-phase rebound,
descent yaw, heading loss and actual ESC temperature remain unqualified.
See flight-1230/common009; task 5183123533b94de08c3a8605bbb6971e.

### 2026-12-30 · magnetic history wait continuity
A fresh, previously aligned magnetic vector now drives the normal tracking
step while the next report awaits its gyro history endpoint. No artificial
sample renewal, delay offset, threshold or 15 s heading timeout change.
Dual-rate wait, expiry and recovery tests and 006/009 host comparisons
cover the change. The earlier slow field bias counterexample remains open;
no claim of flight readiness or physical interference rejection. No ESC
or yaw control changes. See flight-1230/maglive, task 5183123533b94de08c3a8605bbb6971e.

## 2026-12-31 · KTY cycle diagnostics (90b10cdb)
Local, opt-in physical H743 diagnostic image only, never a flight release.
Use a separate build directory with -DCONFIG=micoair_h743-v2_kty
-DKTY_CYCLE_TRACE:BOOL=ON. Omit this option in normal builds. No parameter,
controller design, allocator, native logger or startup policy changes.
The ROMFS seed adds 'kty_cycle_trace 0 0'; existing cards are NOT updated.
A running kty_rpm and effective logger subscription are required.

Four scheduled slots per packet, ~197800 additional ULog bytes/s at 800 Hz.
Check segment (controller lifetime), arm, first (slot sequence), lost, errors,
clears, tick, generation and flags separately. A count below four closes a
segment on normal module exit only. Absent close or externally bounded
window, do not infer tail completeness. status describes periodic(); result
is CycleTrace::Result for output. Ignore fields without Observed, commands
without Candidate (held), height commands with z_cmd=255, publication fields
without Published and allocation values without Receipt. Missing speed is NaN.
Feedback owner is a previous model tick: verify sent <= completed <= entered.
Causal/Known/drive refer to the prediction before current feedback; LearningInput
does not prove adaptation. No field proves ESC delivery. See CycleTrace.hpp.
Host output A/B, synthetic ULog and queue fault tests: engineering report
acfly-1231/g90b10cdb/p0. Actual deadline, RPM freshness and storage margins
remain unverified; climb, rebound and yaw issues open. No hardware authorization.

## 2026-12-31 / restriction review, local candidate from 1072004edf

Y2: use configured ascent span through manual intent and velocity tracking
(unchanged MAX deadband: full stick 4.5 at 5, 7.2 at 8 m/s).
Offboard, position and automatic rate limits are separate. Y3: HITL/SIH
IMU and mag publication modes are defaults only. No propulsion change.
R1/R2: use the actual Navigator target revision for post-interruption retry
and equal-idle release. A new authorized request after idle can reset
persistent airborne state on PX4 landed, without a second stillness test.
R3: accept finite positive relative takeoff targets below 10 cm. This
does not change Navigator completion logic or guarantee liftoff.
Targeted ramp_gap, pilot_modes, height_lock and landing_idle passed host
tests at 250/800 Hz. No hardware operation or qualification.
R6: independent GNSS height and partial estimator output are retained.
Do not forward invalid altitude into vehicle_global_position: native
consumers (including MAVLink integer conversion) require separate review.
No changes to Navigator, native consumers, Y1, Y4, R4 or R5.

Review follow-up: a missing target/vertical datum can also interrupt an
active ground ramp while XY remains valid. Treat it as an interruption,
not permission to retry the old target. Reuse current native landed
evidence (<1.25 s, as before) on each auto retry including the release
tick, even after the MAX flight flag has cleared. No post-capture report
or stillness filter required. Dual-rate ramp_gap reproduced the old
restart then passed; landing_idle covers expiry and landed transitions.

Second review: preserve the interrupted target across same-arm estimator
and controller resets. Record the local-Z early exit before reanchoring,
clear epoch data on arm change, and reject AUTO_TAKEOFF activation
crossings before output. ramp_gap exercises reanchor, reset, retry and
new-arm separation at both cadences. No change to native acceptance.

Queued XY-loss samples invalidate an active ground ramp at the measured
endpoint, not a later scheduler tick. A target between these times can
retry. Idle release now commits only on successful pair publication;
a failed pair preserves idle capture. Dual-rate tests cover observer-only
loss, an interleaved target, and injected publication outcomes.

Each accepted history tuple now reports loss of the required XY or
vertical validity to an active ground ramp before queue overwrite.
Only the newest tuple feeds control. Two-sample loss/recovery and
loss/loss with a target between the two samples passed at both rates.
