# robotarm_mujoco_hardware

ros2_control hardware plugin of the MuJoCo simulation (`robotarm_mujoco_hardware/RobotarmMujocoSystem`). It uses [`mujoco_ros2_control`](https://github.com/ros-controls/mujoco_ros2_control)'s `MujocoSystemInterface` (0.1.2) as an effort-only physics backend and adds a layer that behaves like the real arm towards the controllers. Physics, viewer, reset/pause services and plugins come from the base class. A separate `ament_cmake` package so `robotarm_mujoco` stays pure Python.

## Behaviour

| Claimed on a joint | Torque |
|---|---|
| `effort` | The command (NaN → 0) |
| `position` / `velocity` / `torque_ff` | Servo `kp·(p* − p) + kd·(v* − v) + ki·∫(p* − p) dt + tau_ff`, before every physics step |
| nothing | Servo holding the position at release or at hardware activation |

- **Servo** ([JointServo.hpp](include/robotarm_mujoco_hardware/JointServo.hpp)): moteus-like, on MuJoCo's measured velocity. Output and integral clamped to the effort limit, integral paused while saturated. Gains from `pids_config_file` ([details](../robotarm_mujoco/README.md#position-and-velocity-servo)).
- **Physics thread** ([ServoPlugin.cpp](src/ServoPlugin.cpp)): the servos run in the plugin's `pre_step()` at 1 kHz. The hardware interface only posts targets (`p*`, `v*`, controller time `t_c`) through the [ServoBridge](include/robotarm_mujoco_hardware/ServoBridge.hpp); the plugin shifts them to physics time, `p* + v*·(t − t_c)`, at most 50 ms ahead. The plugin must be loaded (`mujoco_plugins` in `robotarm_mujoco/config/sim_plugins.yaml`), otherwise the interface refuses to start.
- **`torque_ff`**: clamped, NaN → 0, held until the next one, added to the servo torque. Claimed alone, the servo holds position and adds it. The sim servo (80 rad/s) is much stiffer than the moteus loop, so the effect is small.
- **NaN position or velocity only**: the target integrates the velocity, like the moteus.
- **New claims** start at NaN position and 0 velocity, `torque_ff`, effort.
- **Claim rules** as in `moteus_interface`: `effort` with position interfaces is rejected, `friction_velocity` only with `effort`. `friction_velocity` is ignored (no friction or ripple compensation in the sim).
- **World reset**: unclaimed joints hold the reset pose (plugin `on_reset`).
- **Hardware deactivated**: servos let go, the arm hangs limp.

## Why not the base class's own PIDs

- With `position` and `velocity` claimed, only the last started interface runs, so the position command is ignored.
- It differentiates the position error over a jittering period (2 or 3 ms sim time), which made the torque bounce between the limits.
- Unclaimed joints drive to the all-zero start command or keep the last torque, and a world reset switches every joint to position control, also effort-claimed ones.

So `on_init` passes the base class a `HardwareInfo` copy with only `effort` and no `pids_config_file`. This plugin exports its own command interfaces (as in the URDF) and copies of the base state interfaces: `read()` copies states in, `write()` forwards effort claims and posts servo targets.

## Tests

```bash
colcon test --packages-select robotarm_mujoco_hardware && colcon test-result --verbose
```

`test_joint_servo` covers the servo law, clamps, zero period, the gains file and the bridge. The plugins need a running sim and were checked by hand (switches, releases, resets, torque during moves, also under full CPU load).
