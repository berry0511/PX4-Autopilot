# KTY startup (PX4 v1.18.0)

Only the H743-v2 and px4_sitl kty.px4board overlays select this ROMFS.
PX4 merges each overlay on top of the unmodified board default.px4board.
Use the explicit _kty targets below. The default targets are not KTY;
do not use them or old default build artifacts for KTY tests or flashing.
The two rcS files own platform bring-up. They do not source the PX4 rcS,
rc.vehicle_setup or rc.mc_apps. The common rc.kty_apps starts the estimator,
native multicopter land detector and controller in that order. Startup
success is not estimator readiness or permission to arm.

The manifest stages selected PX4 resources, not another platform tree.
The 4001 symlink exposes the original quad-X metadata to the PX4 scanner;
the build copies file contents into ROMFS. Both native airframes expect
rc.mc_defaults, so it is supplied by rc.kty_defaults. Board defaults load
before rc.kty_h743. Do not insert KTY logic in px4fmu_common.

* H743-v2: make micoair_h743-v2_kty. Hardware only, configured Quad X
  (4001), no HITL or passthrough control. The board argument selects a
  literal no-argument controller invocation; NSH handles empty arguments
  differently from POSIX. Existing motor-session authorization still applies.
  The independent boot path does not execute SD-card rc.txt, config.txt,
  extras.txt or external airframe scripts. No hardware flight clearance.
* SITL: load the Gazebo Harmonic development/runtime environment before
  configuration (on ROS Jazzy: source /opt/ros/jazzy/setup.bash, export
  GZ_DISTRO=harmonic). Use make px4_sitl_kty gz_x500. Optionally use HEADLESS=1.
  The native default-world target sets the internal flight profile only
  when no profile has been specified. Do not issue another estimator start.
  STOP, SHADOW and BENCH remain explicit diagnostic choices via the corresponding
  PX4_KTY_X500_* flag. Conflicts fail before starting the simulator.
  Only the default native X500 world/model launched by this target is
  qualified here for startup testing. The build stages the 800 Hz IMU and
  1.25 ms step under kty_gz, without modifying the Gazebo submodule.
  An attached server or custom world must not be assumed to have this timing.

Check the generated etc/init.d/rc.kty_apps and platform rcS, then the
running kty_estimator, kty_control, land_detector and Commander status.
Without arming, check synchronized kty_imu timestamps and 1250 us integrals,
vehicle_attitude and vehicle_local_position publication after initialization,
and that the stock control allocator and multicopter loops are not running.
