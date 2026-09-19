# Control layer

This directory will contain HAL- and RTOS-independent control code: chassis
kinematics, odometry, setpoint limiting and wheel-speed controllers.

The two-wheel RZ7889 output baseline is now present. `MotorOutput` is the only
intended non-zero PWM gateway; it checks `RobotState` around every write and
coasts both bridges when motion is not allowed. The board mapping and RZ7889
truth-table logic remain below this layer.

AB Hall encoder feedback now exists as a 10 ms service snapshot. The
HAL-independent `WheelSpeedEstimator` converts TIM4/TIM8 hardware quadrature counts
using 12 pole pairs, x4 decode and the 56:1 reduction, or 2688 counts per
wheel mechanical revolution.
The control side also has a source-agnostic `WheelSpeedFeedbackSnapshot`, an
incremental PID core and a two-wheel `WheelSpeedController`. Those pieces can
consume either AB Hall or magnetic encoder feedback without knowing which
sensor produced the snapshot. There is still no velocity-command mailbox or
control task, so application startup only enables the timers at zero duty.
Direction signs, minimum effective duty and the zero-speed coast/brake policy
must be measured with the wheels off the ground before any automatic motion
path is connected.

The planned control data path is:

1. Communication publishes the newest velocity command and timestamp to a
   latest-value mailbox; commands never queue into a backlog.
2. A timer-notified control task reads the wheel-speed snapshot, applies
   kinematics and incremental wheel controllers, then computes candidate PWM
   values.
3. The existing motor-output gateway checks command freshness, faults and
   motion inhibits before touching PWM. RZ7889 has no separate enable pin.
4. Any failed check writes zero output immediately. A hardware protection ISR
   must also be able to disable the driver without waiting for the RTOS.

The control task will run above service tasks, while the system safety task
supervises deadlines and feeds the watchdog only when all required task
heartbeats are fresh.

The pure software pieces for that path now exist:

- `chassis_kinematics` converts chassis twist to dual-wheel setpoints and
  can also reconstruct a chassis twist from wheel feedback snapshots.
- `chassis_controller` combines chassis command freshness checks, kinematics
  and the existing wheel-speed controller into a pure control core. It also
  clamps absolute command magnitude and applies a slew limit before any wheel
  setpoint is generated. When the command is a straight forward drive and the
  IMU yaw snapshot is fresh, it latches the current heading and uses a PID
  correction to keep the robot tracking that heading.
- `chassis_command_mailbox` is the latest-value command store that the future
  communication layer can publish into without building a backlog.
- The remaining integration work is to connect a latest-value command mailbox,
  schedule the RTOS task, and then feed `MotorOutput` only from the control
  core.
