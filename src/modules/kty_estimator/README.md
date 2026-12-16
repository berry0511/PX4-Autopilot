# kty_estimator: input shadow only

Manual start only. Leave EKF2 and land_detector running. No standard navigation, health, bias or control publications.
The private kty_imu_frame topic contains integrated FRD specific force and angular increments plus a relative rotation since the start of the current uninterrupted epoch. It is not an attitude estimate. No alignment, learned bias, aided correction, coning correction, velocity or position fusion. Do not feed these outputs to a controller.

An epoch restarts at identity before integrating its first sample. Device IDs are the latest sensor_selection snapshot, not an atomic association with an IMU sample. Gaps, clipping, calibration changes, nonmonotonic timestamps and invalid data break continuity. A stopped stream produces no fresh frames. Missed counts track uORB generation skips; dropped counts are local rejections/publication failures, not transport loss.

After a SITL build, run test/sih.py with Python and pexpect from a writable scratch directory with instance 7 unused. It launches local SIH without arming, logs smoke.log, checks two manual cycles and checks for standard estimates. test/frame.cpp exercises the production input header with assertions enabled and generated SITL headers.
