# kty_estimator: manual IMU diagnostics only

The KTY targets exclude EKF2, ATT and LPE. No navigation estimate or fallback.
Do not fly. Keep the native land detector. Accept only the selected device pair;
restart gyro-only relative rotation on gaps, clipping, calibration or source changes.

Run test/smoke.py from scratch with the native Gazebo environment and instance
7 free. It checks isolation, not accuracy. Only the evaluator may read Gazebo
ground truth. No simulator truth or estimator output is an input to KTY.
