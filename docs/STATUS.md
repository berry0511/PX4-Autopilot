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
