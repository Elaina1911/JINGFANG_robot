# Control layer

This directory will contain HAL- and RTOS-independent control code: chassis
kinematics, odometry, setpoint limiting and wheel-speed controllers.

The RZ7889 device mapping, STM32 PWM backend and safety-gated motor-output
gateway now exist. Chassis kinematics, encoder resolution and closed-loop control
ownership are still not fixed, so no control task publishes non-zero motor commands
yet. Until those interfaces are defined, the safety state remains in `STANDBY`.

The planned control data path is:

1. Communication publishes the newest velocity command and timestamp to a
   latest-value mailbox; commands never queue into a backlog.
2. A timer-notified control task reads encoders, applies kinematics and wheel
   controllers, then computes candidate PWM values.
3. A single motor-output gateway checks command freshness, faults, motion
   inhibits and hardware-enable state before touching PWM/driver-enable pins.
4. Any failed check writes zero output immediately. A hardware protection ISR
   must also be able to disable the driver without waiting for the RTOS.

The control task will run above service tasks, while the system safety task
supervises deadlines and feeds the watchdog only when all required task
heartbeats are fresh.
