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

VerticalObserver.hpp is an isolated vertical ESO research kernel, not
linked to flight. Call reset with the observation rate, then alternate
correct (ENU vertical acceleration, gravity removed) and feedback (last
completed thrust percent, current tilt cosine), even when the slower
controller holds its command. MAX ctrl_Main.cpp:722–755 specifies 800 Hz
and a divider of 2. Do not resample 250 Hz diagnostics as 800 Hz feedback.
Reference defaults: float lag 0.07 s, bandwidth 2 (tracker pole 20),
residual cutoff 4 Hz; seed 0 or 30 according to the caller. No new knobs.
PX4 LowPassFilter2p has float coefficients and different stored states;
the MAX residual requires double input/output histories and zero reset.
Use scalar equal-pole dynamics rather than importing a three-axis module.
Output gain clipping does not clip the tracker. Invalid order, nonfinite
arithmetic or input outside the diagnostic domain invalidates the observer
until reset. These guards are KTY policy. No timing/authorization adapter,
automatic hover command, or claims of physical identification.

RateObserver.hpp: one ordinary multirotor rate axis, second-order filters,
fixed zero/one/two notch snapshot. Use Profile{} for roll or pitch and
Profile::yaw(hz) for yaw (MultiRotor_Init uses one tick, not T2). Rate
in rad/s. Return the completed axis allocation in MAX model units and
the effective battery/density scale together after correction; repeat the
held pair on divider ticks. The rate prediction uses previous power,
then the new scaled input changes power. Zero the disturbance derivative
on ground, not the residual or filtered state. Never use normalized PX4
torque directly. Caller still owes the scale calculation, freshness,
flight state and allocation identity. Neither the FFT selector nor
in-flight notch changes, other orders or helicopter dynamics are covered.
ObserverSection shares double direct-form histories with VerticalObserver.
PX4 NotchFilter and LowPassFilter2p use float coefficients and do not
expose the four-delay residual shift. No observer is linked into flight.
