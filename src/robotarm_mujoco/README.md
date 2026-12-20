# robotarm_mujoco

MuJoCo simulation of the arm with the same controllers, `controllers.yaml`, mode manager and command interfaces as the real robot. The hardware plugin is [`robotarm_mujoco_hardware`](../robotarm_mujoco_hardware), a thin layer over [`mujoco_ros2_control`](https://github.com/ros-controls/mujoco_ros2_control).

> [!IMPORTANT]
> Position and velocity are followed by a generic sim servo, not a model of the moteus position loop, and the model parameters are approximate. Use the sim for wiring, interface claims, mode switching and controller behaviour, not for tracking performance or real-arm gains.

## Usage

```bash
ros2 launch robotarm_mujoco sim.launch.py                       # with the MuJoCo viewer
ros2 launch robotarm_mujoco sim.launch.py headless:=true rviz:=true
```

| Argument | Default | |
|---|---|---|
| `tool` | `none` | File in `robotarm_description/urdf/tools/` without `.xacro` |
| `headless` | `false` | No viewer |
| `rviz` | `false` | Also start RViz |
| `software_rendering` | `true` | Mesa software OpenGL; hardware rendering hangs on VS Code's forwarded X display in the dev container |
| `sim_params` | `config/sim_params.yaml` | Friction, timestep, viewer drag spring |
| `sim_pids` | `config/sim_pids.yaml` | Sim servo gains |
| `controller_params` | none | YAML applied after `controllers.yaml`, for sim-only gains |
| `joint_state_rate` | `50` | Hz; use 500 for the push test |

VS Code task: **Run Sim**. The hardware starts inactive and all controllers are loaded inactive, as on the robot. Switch modes through the mode manager ([docs/controller_switching](../../docs/controller_switching/README.md)):

```bash
ros2 service call /mode_manager/set_mode robotarm_interface/srv/SetMode "{target: {mode: 2}}"  # JOINT_STREAM
```

- While the hardware is inactive the arm hangs limp (physics runs from the start, so it falls onto its limits). An unclaimed joint on active hardware holds its position, like an idle moteus.
- To start from a pose: pause, reset with a pose override, unpause. Claims survive a reset; an already active hold stays anchored at the old pose. `push_test --pose` does the sequence correctly.
  ```bash
  ros2 service call /mujoco_ros2_control_node/set_pause mujoco_ros2_control_msgs/srv/SetPause "{paused: true}"
  ros2 service call /mujoco_ros2_control_node/reset_world mujoco_ros2_control_msgs/srv/ResetWorld \
    "{state_overrides: {joint_states: {name: [axis1,axis2,axis3,axis4,axis5,axis6], position: [0.3,-0.9,0.8,0.5,0.6,0.4]}}}"
  ros2 service call /mujoco_ros2_control_node/set_pause mujoco_ros2_control_msgs/srv/SetPause "{paused: false}"
  ```
- In the viewer, double-click a link and Ctrl + right-drag to push it (a spring, `mouse_stiffness` 10). Only for rough poking.
- *"Authorization required"* from the viewer or RViz: run `xhost +local:` on the host once per login.

## Push test

Pushes a body with a defined wrench, releases it and fits each joint's free response (overshoot, ζ, damped frequency, 5 % settling time) next to the ζ and f_n the gains should give at that pose ([docs/dynamics](../../docs/dynamics/README.md)).

```bash
ros2 launch robotarm_mujoco sim.launch.py joint_state_rate:=500
ros2 control set_hardware_component_state moteus_hardware_system active
ros2 run robotarm_mujoco push_test --pose 0.3 -0.9 0.8 0.5 0.6 0.4          # 10 N down on the elbow, 0.3 s
ros2 run robotarm_mujoco push_test --pose 0.3 -0.9 0.8 0.5 0.6 0.4 \
  --body stage6 --point 0 0 0.1 --force 0.5 0 0 --duration 1.5             # 0.5 N at a 10 cm tool tip
```

| Option | Default | |
|---|---|---|
| `--pose` | | 6 angles: deactivate, pause, reset, activate (hold anchors there), unpause |
| `--body` | `stage3` | `stage1` to `stage6` |
| `--force`, `--torque` | `0 0 -10`, `0 0 0` | N, Nm, world frame |
| `--point` | `0 0 0` | m, in the body frame |
| `--duration` | `0.3` | s; long pushes settle first and fit cleanest |
| `--record` | `3.0` | s after release |
| `--csv` | | `t, axis1..axis6`, `t = 0` at the push |
| `--tool`, `--params`, `--controllers` | installed files | For the expected values |

It prints the joint torques of the push and warns if a joint rests on a limit or the floor, or if the pushed body's own joint gets no torque (`stage5`/`stage6` originate in the wrist center: use `--point`). In the result, **anchor slid** means the push exceeded the breakaway torque; **coupled** means the joint moved further after release than its deflection, so there is nothing to fit. Joints under 1 mrad are skipped.

The wrench comes from `ExternalWrenchPlugin` (`/external_wrench/apply_wrench`, always loaded). It applies the wrench in the **body frame** despite its docs; `push_test` converts.

## Model

`sim.launch.py` converts the URDF to MJCF on every start into `$ROS_HOME/robotarm_mujoco/`; nothing generated is committed. Changes take effect after `colcon build`. Without ROS:

```bash
ros2 run robotarm_mujoco robotarm_mjcf -o /tmp/robotarm_mjcf [--tool none] [--params my_params.yaml]
ros2 run mujoco_vendor simulate /tmp/robotarm_mjcf/scene.xml
```

The converter ([mjcf.py](robotarm_mujoco/mjcf.py)) runs xacro on [robotarm_sim.urdf.xacro](urdf/robotarm_sim.urdf.xacro), compiles it with MuJoCo's URDF compiler and adds:

- visual geoms (group 2, no contacts) and convex collision geoms (group 3, hidden);
- sites for `Base_1`, `flange`, `tcp` and tool links, which MuJoCo merges into their parents;
- `armature` from the URDF `<armature>` (same value as `robotarm_rbd`), `damping` and `frictionloss` from `sim_params.yaml`;
- one `<motor>` per joint, limited to the URDF effort;
- a base/first-link contact exclusion, and `scene.xml` with floor and light.

`sim_params.yaml` must not contain `armature`, `rotor_inertia` or `gear_ratio` (error). `frictionloss: 0` is the strict setting for checking gravity compensation. The light wrist needs a realistic armature: axis6's link alone is 2.6e-5 kg·m², and with armature 0 every 500 Hz damper on it chatters.

## Position and velocity servo

Per joint, in `robotarm_mujoco_hardware`, shaped like the moteus loop:

```
tau = kp·(p* − p) + kd·(v* − v) + ki·∫(p* − p) dt
```

Output and integral are clamped to the effort limit (integral pauses while saturated). It runs as the `robotarm_servo` plugin on the physics thread at 1 kHz and moves the target to physics time (`p* + v*·(t − t_c)`, ≤ 50 ms ahead), which cut torque spikes under load from about 4 % to under 1 % of cycles (0 with `enforce_command_limits` off).

| Claimed | Behaviour |
|---|---|
| `position` + `velocity` | Servo to the target |
| `torque_ff` | Added to the servo torque, clamped, NaN → 0 |
| `velocity` only, or NaN position | Target integrates the velocity |
| nothing | Holds the position at release |
| `effort` | Applied directly; mixing with position interfaces is rejected |
| `friction_velocity` | Accepted with `effort`, ignored |

Gains ([sim_pids.yaml](config/sim_pids.yaml)) give ζ = 1 at 80 rad/s for a reference inertia per joint; retune if the armature changes a lot (formulas in the file header).

The sim has its own ros2_control block ([robotarm_sim.ros2_control.xacro](urdf/robotarm_sim.ros2_control.xacro)) without transmissions, so the joint list exists twice; a test fails if they differ.

## What is not modelled

Modelled: rigid body dynamics from CAD, armature, viscous and dry friction, joint and effort limits, self-collision. Not modelled: the moteus position and current loops, torque bandwidth, cogging and ripple, belt elasticity and backlash, encoder quantisation, CAN latency, and the friction and ripple compensation of `moteus_interface` (sim friction acts uncompensated). Controllers run at 500 Hz against 1 kHz physics.

## Tests

```bash
colcon test --packages-select robotarm_mujoco && colcon test-result --verbose
```

[test_mjcf.py](test/test_mjcf.py) checks the converted model against Pinocchio from the same URDF: joints and limits, armature, gravity torques and mass matrix, TCP pose, a 2 s gravity feedforward hold, that the vendored MuJoCo compiles the scene, and the ros2_control block (joints, interfaces, plugin, servo gains). `robotarm_rbd` is checked against Pinocchio in its own tests.
