# KTY control reference kernels

HeadingTarget.hpp covers only the numeric portion of MAX ctrl_Position.cpp
787–807 (BodyHeadingXY_AngleLimit). No module startup, mode ownership,
timing, actuator writes or estimator subscription. Not linked into flight.
Use PX4 matrix::Dcm2 for rotation; generic stick or trajectory processing
does not implement this tracker + alignment split and limit convention.
Inputs are FLU cm/s, target tracker yaw and separate alignment in ENU
radians, speed cap in cm/s and roll/pitch limits in radians. The reference
PC_maxVelXY default is 1500; caller supplies the profile, not a new gain.
Nonpositive speed cap means uncapped here, not permission to fly.
Negative angle limits remain sentinels. Reject invalid results.
Do not add alignment to a yaw already in the aligned frame or substitute
magnetic declination, measured heading or simulator truth for tracker yaw.
Host test: compile test/heading_target.cpp with the SITL include paths
and preprocessor definitions, assertions enabled, and run it.
