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

* H743-v2: make micoair_h743-v2_kty. Hardware only; 4001 is the
  packaged multicopter profile, not an application startup ID check. No HITL
  or passthrough control. DShot and PWM startup follow PX4 ordering. Application
  startup does not prove either driver succeeded or any motor can be driven.
  The independent boot path does not execute SD-card rc.txt, config.txt,
  extras.txt or external airframe scripts. No hardware flight clearance.
* SITL: load the Gazebo Harmonic development/runtime environment before
  configuration (on ROS Jazzy: source /opt/ros/jazzy/setup.bash, export
  GZ_DISTRO=harmonic). Use make px4_sitl_kty gz_x500. Optionally use HEADLESS=1.
  The startup script starts both KTY modules. Do not start them twice.
  The staged native models are gz_x500 (4001, default) and
  gz_x500_lidar_down (4016, LW20 payload). Select the model via the native
  make target or Tools/kty/gazebo.sh gz_x500_lidar_down. Model-specific
  values are defaults; verify retained geometry, inertia, motor mapping
  and response when changing models. Explicit SYS_AUTOCONFIG still resets.
  An explicit replay log uses the native replay command in a separate
  startup path (no flight stack or Gazebo); the module is optional and
  not enabled by these scripts. Use the original 250 Hz IMU and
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
with an operator profile. In particular, older profiles may lack
`kty_vertical_status 0 0`. Check all four KTY status/loss entries before logging.

## H743-v2 SIH (bench only; not a Gazebo client)

Build `make micoair_h743-v2_kty_sih`. The independent overlay selects
`kty_common/sih` for the dedicated airframe registry and NSH boot script.
1100 Quad X is the default and presently the packaged SIH profile.
Other airframes require matched SIH dynamics and a compiled-in adapter.
Use only the identically named .px4 from this target's build directory.
No additional boot flags or external simulator are required. Do not fly it.
Keep physical motors disconnected for bench verification.

Only virtual motors: PX4 control_allocator -> pwm_out_sim (HIL_ACT) ->
actuator_outputs_sim -> simulator_sih. There is no DShot, PWM or TAP ESC
driver in this build. Commander and sensors run in HIL mode. KTY consumes
integrated IMU, simulated magnetometer, barometer and sensor_gps, not the
simulator truth topics. Simulated GNSS binds to the actual simulated device.
SITL and SIH require fresh local sampling timestamps; receipt-only HIL GPS
uses the board receipt time, never the simulator UTC clock.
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

### Switching simulation profiles

Old images wrote nominal values as saved overrides. In particular the original
X500 diagonal is 0.024, 0.024, 0.044 kg m²; the LW20 defaults are 0.024138,
0.024140, 0.044014. Before starting a run, review saved overrides against
the selected SDF, including geometry, motor response and output range.
Reset only obsolete overrides, retaining intentional payload changes. On
the payload profile, non-nominal saved inertias generate warnings, not resets.
The Gazebo/SIH adapters expect motor functions 101 through 104 in index order;
the HITL bridge checks this at connection. An attached Gazebo model's name
cannot prove its physical content. Verify custom instances independently.

Native range reversal is not motor direction or ESC 3D mode. SITL and SIH
report a configured reversal mask without vetoing it. Verify the active
channels before testing; a reversed motor range need not match the simulator.
The host HITL speed conversion assumes non-inverted channels 1–4 only.
