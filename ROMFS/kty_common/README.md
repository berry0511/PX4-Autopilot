# KTY startup (PX4 v1.18.0)

The H743-v2 and px4_sitl kty.px4board overlays select this ROMFS.
PX4 merges each overlay on top of the unmodified board default.px4board.
Use the explicit _kty targets below. The default targets are not KTY;
do not use them or old default build artifacts for KTY tests or flashing.
The two rcS files own platform bring-up. They do not source the PX4 rcS,
rc.vehicle_setup or rc.mc_apps. The common rc.kty_apps starts the estimator,
native multicopter land detector, PX4 control_allocator and KTY controller in that order. Startup
success is not estimator readiness or permission to arm.

The manifest stages selected PX4 resources, not another platform tree.
The 4001 symlink exposes the original quad-X metadata to the PX4 scanner;
the build copies file contents into ROMFS. Both native airframes expect
rc.mc_defaults, so it is supplied by rc.kty_defaults. Board defaults load
before rc.kty_h743. Do not insert KTY logic in px4fmu_common.

* H743-v2: make micoair_h743-v2_kty. Hardware only, configured Quad X
  (4001), no HITL or passthrough control. Both targets invoke kty_control start.
  The independent boot path does not execute SD-card rc.txt, config.txt,
  extras.txt or external airframe scripts. No hardware flight clearance.
* SITL: load the Gazebo Harmonic development/runtime environment before
  configuration (on ROS Jazzy: source /opt/ros/jazzy/setup.bash, export
  GZ_DISTRO=harmonic). Use make px4_sitl_kty gz_x500. Optionally use HEADLESS=1.
  The startup script starts both KTY modules. Do not start them twice.
  Only the default native X500 world/model launched by this target is
  qualified here for startup testing. Use the original 250 Hz IMU and
  4 ms physics step. No KTY world or model override is needed.
  An attached server or custom world must not be assumed to have this timing.

Check the generated etc/init.d/rc.kty_apps and platform rcS, then the
running kty_estimator, kty_control, land_detector and Commander status.
Without arming, check synchronized kty_imu timestamps and 4000 us SITL integrals,
vehicle_attitude and vehicle_local_position publication after initialization,
and that control_allocator runs but the stock multicopter controllers do not.
A stock allocator may publish even while disarmed; verify actual ESC output.
Use the PX4 logger_topics.txt format. Startup seeds a missing profile but never
replaces an existing one. Merge logger_topics.txt entries by hand on a system
with an operator profile.

### H743-v2 KTY: disarmed DShot300

With one-way DShot300 and no serial telemetry, the callback-driven DShot
driver refreshes STOP every 20 ms while disarmed. Early allocator callbacks
do not add frames. This targets the AM32 reference firmware's check for
more than 30 zero inputs in the first second. A STOP wake crossing the
arming edge cannot start the motors from cached values before the first
motor callback update. Armed output then uses normal PX4 scheduling.
Actuator tests, ESC calibration and commands bypass this pacing. Verify
actual signal timing at the ESC; actuator_outputs in ULog is downsampled.

## H743-v2 SIH (bench only; not a Gazebo client)

Build `make micoair_h743-v2_kty_sih`. The independent overlay selects
`kty_common/sih` for the PX4 1100 Quad X metadata and NSH boot script.
Use only the identically named .px4 from this target's build directory.
No additional boot flags or external simulator are required. Do not fly it.
Keep physical motors disconnected for bench verification.

Only virtual motors: PX4 control_allocator -> pwm_out_sim (HIL_ACT) ->
actuator_outputs_sim -> simulator_sih. There is no DShot, PWM or TAP ESC
driver in this build. Commander and sensors run in HIL mode. KTY consumes
integrated IMU, simulated magnetometer, barometer and sensor_gps, not the
simulator truth topics. The SIH GNSS device has bus/address 0/0 and an
asynchronous measurement timestamp; the GZ 1/1 timestamp contract is unchanged.
Nominal H743 grid: 800 Hz observer, 400 Hz control; measure on the board.

Uses the board manual control path (SBUS/CRSF receiver on RC, stabilized,
altitude or position control). Automatic guidance shares the same controller. No automatic arming.
Parameters use a separate microSD file `/fs/microsd/kty_sih.bson`; verify
receiver calibration and channel mapping separately. Check while disarmed:
`simulator_sih status`, `pwm_out_sim status`, `kty_estimator status`,
`kty_control status`, `commander status` and `listener input_rc`.
Do not treat an absent receiver as a successful controller test.

For separate host SITL run `Tools/kty/gazebo.sh` (GUI by default) from this
checkout. This wrapper loads ROS Jazzy/Harmonic and invokes the native make
target; it never flashes or connects to the SIH board. Set KTY_BUILD_ENV to
your PX4 Python environment if the cached interpreter is unavailable.
