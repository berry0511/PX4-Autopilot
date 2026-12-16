# kty_estimator: manual, read-only IMU shadow

Consume vehicle_imu increments only when both device IDs match sensor_selection.
No matching pair means no propagation; never substitute instance zero. A gap,
rejection, calibration or selection change restarts gyro-only relative rotation.
No alignment, bias learning, aiding, navigation output or private topic.
Keep EKF2 and land_detector running. This is not an EKF2 replacement yet.

After building SITL, run test/run_imu.py and test/smoke.py from a scratch directory
with instance 7 free. The latter defaults to SIH; set PX4_SIM_MODEL=gz_x500
and HEADLESS=1 for native Gazebo. Neither test arms.
