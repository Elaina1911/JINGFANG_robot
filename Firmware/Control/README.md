# Control layer

This directory will contain HAL- and RTOS-independent control code: chassis
kinematics, odometry, setpoint limiting and wheel-speed controllers.

The two-wheel RZ7889 output baseline is now present. `MotorOutput` is the only
intended non-zero PWM gateway; it checks `RobotState` around every write and
coasts both bridges when motion is not allowed. The board mapping and RZ7889
truth-table logic remain below this layer.

There is still no velocity-command mailbox, encoder feedback or control task,
so application startup only enables the timers at zero duty. Direction signs,
minimum effective duty and the zero-speed coast/brake policy must be measured
with the wheels off the ground before any automatic motion path is connected.

The planned control data path is:

1. Communication publishes the newest velocity command and timestamp to a
   latest-value mailbox; commands never queue into a backlog.
2. A timer-notified control task reads encoders, applies kinematics and wheel
   controllers, then computes candidate PWM values.
3. The existing motor-output gateway checks command freshness, faults and
   motion inhibits before touching PWM. RZ7889 has no separate enable pin.
4. Any failed check writes zero output immediately. A hardware protection ISR
   must also be able to disable the driver without waiting for the RTOS.

The control task will run above service tasks, while the system safety task
supervises deadlines and feeds the watchdog only when all required task
heartbeats are fresh.
