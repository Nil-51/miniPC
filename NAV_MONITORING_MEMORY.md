# Navigation monitoring memory

Last updated: 2026-12-09 21:31 China Standard Time

## Standing request

Continue monitoring `ros2 launch cod_bringup multiplenav_launch.py` for the
Cod Nav 27 robot during electronic-control integration. Report problems,
measurements, and solutions.

The user explicitly instructed: **do not change the navigation controller**.
Do not switch the controller plugin or alter controller frequency/control
parameters unless the user explicitly asks again.

## Current state at end of day

- Navigation was stopped at approximately 21:29:57.
- No continuous navigation monitor is running.
- Only the Livox lidar, RViz, and static TF nodes remained visible after the
  final shutdown.
- The robot was tested both on the ground and while lifted/airborne.
- The latest code has been built successfully, but there is still a mechanical
  low-speed jitter issue in the chassis at commands around 0.01 m/s.

## Last monitored run

- Launch started: 2026-12-09 21:27:56
- Main processes stopped: 2026-12-09 21:29:57
- Launch directory:
  `/home/cod-sentry/.ros/log/2026-12-09-21-27-56-290502-codsentry-90414`
- Controller log:
  `/home/cod-sentry/.ros/log/controller_server_90446_1796822876468.log`
- BT navigator log:
  `/home/cod-sentry/.ros/log/bt_navigator_90450_1796822876469.log`
- Serial-node log:
  `/home/cod-sentry/.ros/log/cod_serial_90445_1796822876461.log`

## Code changes completed today

### Stable `/Odometry.twist`

Files:

- `src/small_point_lio/src/small_point_lio_node.cpp`
- `src/small_point_lio/src/small_point_lio_node.hpp`

Implemented:

- Estimate planar velocity from a 0.10-0.20 second pose window instead of
  differentiating adjacent 50 ms frames.
- Apply EMA smoothing with alpha 0.25.
- Limit linear-speed change to approximately 2.0 m/s2.
- Limit angular-speed change to approximately 4.0 rad/s2.
- Reset all filter history after a timestamp gap greater than 0.5 seconds.
- Transform world-frame planar velocity into `base_link`.

Result:

- The previous zero-twist condition was fixed.
- Raw pose jitter previously produced twist spikes around +/-0.5 m/s.
- After filtering, an airborne run held twist mostly within about +/-0.03 m/s
  and never exceeded 0.10 m/s during a 25-second check.
- MPPI optimization failures dropped from hundreds to zero in that run.
- `small_point_lio` builds successfully. The only build warning was the
  unrelated missing optional `livox_ros_driver2`.

### Serial output smoothing

File:

- `src/ros2_simple_serial/src/cod_serial.cpp`

Current implementation:

- Exponential low-pass filter: alpha 0.05.
- Final component deadband: 0.004 m/s.
- Filter state resets after a 500 ms command gap using `steady_clock`.
- Current active axis assignments:
  - `float vx = filtered_vx`
  - `float vy = filtered_vy` (no y negation currently)
  - `float vz = msg->linear.z`

Important:

- A comment currently says the chassis physical y axis is opposite ROS
  `base_link`, but the active line does **not** negate y. Confirm this before
  changing direction-related behavior.
- `angular.z` is intentionally not sent because the user instructed that the
  z channel should remain unchanged; `linear.z` remains the third serial value.

Result:

- The serial node crash caused by comparing a newly initialized ROS time was
  fixed by switching to `std::chrono::steady_clock`.
- In the final monitored run, the last 300 serial frames were continuous and
  nonzero, with no sign reversals. Values were approximately:
  - `vx = 0.006-0.012 m/s`
  - `vy = 0.010-0.013 m/s`
- Therefore ROS-side command smoothing is working.
- The steering wheels still jittered at this very low speed.

### Velocity smoother

File:

- `src/cod_bringup/params/multiplenav2_params.yaml`

Current value:

- `deadband_velocity: [0.01, 0.01, 0.01]`

Higher values of 0.03 m/s stopped jitter but also reduced low-speed navigation
to zero. Do not use a large global deadband as the final fix.

## Controller state: must remain unchanged

- Controller plugin: `goal_approach_controller::GoalApproachController`
- Inner plugin: `nav2_mppi_controller::MPPIController`
- Controller frequency: 50.0 Hz
- MPPI time steps: 80
- MPPI model dt: 0.02 s
- MPPI batch size: 1500
- MPPI regeneration: disabled
- Robot footprint:
  `[[0.28, 0.26], [0.28, -0.32], [-0.28, -0.32], [-0.28, 0.26]]`

## Remaining unresolved issue

The command chain is now smooth, but the physical chassis still stutters at
very low speed. The problem is downstream of Nav2/MPPI and the serial low-pass:

- Around 0.01 m/s, the lower-level wheel controller appears to alternate
  between starting and stopping.
- Raising the Nav2 deadband removes jitter but can leave the robot at zero
  speed.
- Lowering the deadband restores speed but reintroduces low-speed stutter.

## Recommended one-time final fix (not applied)

Do not continue tuning the controller. Implement a hysteretic minimum-speed
shaper at the serial output or, preferably, in the motor controller:

1. Calculate desired speed `s = hypot(vx, vy)`.
2. While stopped, require `s >= 0.012 m/s` before starting.
3. While moving, if `s < 0.08 m/s`, preserve direction and output at least
   `0.04 m/s`; pass larger commands unchanged.
4. Return to stopped only after `s < 0.004 m/s` for 250 ms.
5. Keep the controller itself untouched.

This avoids operation in the unstable 0.01 m/s region while preventing the
command from being permanently suppressed.

## Resume instruction

On return, start `multiplenav_launch.py`, send one short attended goal, and ask
Codex to monitor. Inspect the new launch log rather than relying on old process
IDs. Do not modify the navigation controller unless explicitly requested.
