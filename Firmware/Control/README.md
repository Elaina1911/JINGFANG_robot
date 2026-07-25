# Control layer

This directory will contain HAL- and RTOS-independent control code: chassis
kinematics, odometry, setpoint limiting and wheel-speed controllers.

No motor-control API is added yet because wheel count, motor driver interface,
encoder resolution and control ownership have not been fixed. Until those
interfaces are defined, the safety state remains in `STANDBY` and no module can
request motor output.
