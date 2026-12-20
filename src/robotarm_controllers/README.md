# robotarm_controllers

ros2_control controllers for the arm, exported as pluginlib plugins ([robotarm_controllers_plugins.xml](robotarm_controllers_plugins.xml)). The math and realtime internals are in [THEORY.md](THEORY.md).

| Plugin `robotarm_controllers/...` | Purpose | Claims |
|---|---|---|
| [`CartesianJogController`](#cartesianjogcontroller) | Jerk-limited Cartesian jogging and small steps of the TCP | `position`, `velocity` or a downstream reference |
| [`JointStreamController`](#jointstreamcontroller) | Jerk-limited following of streamed joint targets (teleoperation) | `position`, `velocity` or a downstream reference |
| [`CartesianImpedanceController`](#cartesianimpedancecontroller) | Gravity compensation (`gc`) or Cartesian impedance, chainable | `effort`, `friction_velocity` |
| [`FeedforwardController`](#feedforwardcontroller) | Passes a joint reference to the moteus position loops plus inverse dynamics as `torque_ff`, chainable | `position`, `velocity`, `torque_ff` |
| [`HoldController`](#holdcontroller) | Holds the activation pose as reference of a downstream controller | a downstream reference |

With `chain_to` set, the jog and stream controllers write `position`, `velocity`, `acceleration` into a downstream controller instead of the hardware:

- into `ff_controller` (FeedforwardController): position controlled with dynamics feedforward. This is how `robotarm_bringup` runs them.
- into `cartesian_impedance_controller`: compliant.

The hardware rejects `effort` together with `position`/`velocity`/`torque_ff` on the same joint, so feedforward torque on top of position control only works through `ff_controller`.

All controllers are spawned inactive by `robotarm_bringup`. Switch through the `mode_manager`, not by hand ([docs/controller_switching](../../docs/controller_switching/README.md)):

```bash
ros2 service call /mode_manager/set_mode robotarm_interface/srv/SetMode "{target: {mode: 3}}"
```

| Mode | Active chain |
|---|---|
| 2 `JOINT_STREAM` | `joint_stream_controller` → `ff_controller` |
| 3 `CARTESIAN_JOG` | `cartesian_jog_controller` → `ff_controller` |
| 5 `GRAVITY_COMP` | `gc_controller` |
| 6 `IMPEDANCE` | `cartesian_impedance_controller` (holds the activation pose) |
| 7 `IMPEDANCE_JOG` | `cartesian_jog_controller_impedance` → `cartesian_impedance_controller` |

Parameter values used on the arm are in [`robotarm_bringup/config/controllers.yaml`](../robotarm_bringup/config/controllers.yaml).

## Build and test

```bash
colcon build --packages-select robotarm_controllers
colcon test --packages-select robotarm_controllers && colcon test-result --verbose
```

Builds as `Release` by default, debug builds caused overruns in the realtime loop (`-DCMAKE_BUILD_TYPE=Debug` to override).

| Test | Checks |
|---|---|
| `test_cartesian_jog_rt_alloc` | No heap allocation in `update()` (malloc interposed, log output excluded, negative control), increment distances, accumulation, handover to jogging, abort at a joint limit |
| `test_cartesian_impedance` | No allocation in both modes; gravity at rest, spring pulls to the reference ($J^T K J$), damping dissipates, every closed-loop mode has the configured $\zeta$, joint damping cap bounded and continuous through the wrist singularity, spring norms, no torque into a joint limit, ramp, rate limit, clamp, stale references, parameter validation |
| `test_feedforward`, `test_hold` | No allocation, feedforward equals the inverse dynamics, NaN handling, both ramp starts, rate limit, clamp, holding and re-latching |

The tests run `update()` without a controller manager and without physics. Shared helpers are in `test/test_helpers.hpp`.

Common to all controllers: if `update()` returns `ERROR`, the controller manager deactivates it in the same cycle and the drives hold their position. Joint names, limits and the TCP come from the URDF through `robotarm_rbd` (except in `JointStreamController` and `HoldController`). `update()` never allocates (see [THEORY.md](THEORY.md#realtime-considerations)).

## CartesianJogController

Moves the TCP with a commanded twist or by small relative steps. Smooths the twist with Ruckig (jerk limited), keeps joint velocities and position limits without bending the path, corrects the drift of velocity-level IK, and stops when the arm doesn't follow.

### Interfaces

| Type | Name | Notes |
|---|---|---|
| Command | `<joint>/position`, `/velocity` | Or `<chain_to>/<joint>/position`, `/velocity`, `/acceleration` when chained |
| State | `<joint>/position`, `/velocity` | |
| Topic | `~/twist_cmds` (`geometry_msgs/TwistStamped`) | Linear velocity of the TCP origin (m/s), angular velocity (rad/s) |
| Topic | `~/increment_cmds` (`robotarm_interface/CartesianIncrement`) | Relative steps: `linear` in m, `angular` in rad per axis |

`header.frame_id` selects the frame for both topics: empty or `Base_1` is the base frame, `tcp` the tool frame, anything else is dropped. The reference point is always the TCP, so a pure rotation turns the tool in place. Each component is clamped per axis in the commanded frame. `header.stamp` is ignored.

**Twists.** A non-zero twist older than 250 ms is set to zero and Ruckig brakes. Publish at > 4 Hz while a jog button is held, one zero twist on release, nothing while idle. Emergency stop is not done over this topic.

```bash
ros2 topic pub -r 50 /cartesian_jog_controller/twist_cmds geometry_msgs/msg/TwistStamped \
  "{header: {frame_id: 'tcp'}, twist: {linear: {x: 0.0, y: 0.0, z: 0.02}}}"
```

**Increments.** One message is one step, clamped to `max_increment_*`. Steps add up, also while the arm moves; a group of steps is a run, which ends when the target is reached.

| Situation | Result |
|---|---|
| Step while idle (twist zero, at rest) | Run starts in the step's frame |
| Step during a run, same frame | Added to the target |
| Step during a run in the other frame, while jogging or braking, or base + tool steps in one cycle | Dropped (warning) |
| New twist message during a run | Run ends, jogging continues smoothly |
| Joint stuck in front of its limit | Run aborted, arm brakes (warning) |

There is no feedback topic; a step that can't be done fully is simply not done fully. Increments have no deadman: an accepted run finishes even if the sender goes quiet, and the outstanding distance is not capped.

```bash
ros2 topic pub --once /cartesian_jog_controller/increment_cmds robotarm_interface/msg/CartesianIncrement \
  "{header: {frame_id: ''}, linear: {x: 0.001}}"
```

### Parameters

Read in `on_configure`; a violated constraint fails configuration. The Cartesian velocity, acceleration and jerk limits are not validated (a non-positive value shows up as a Ruckig error).

| Parameter | Default | Constraint | Meaning |
|---|---|---|---|
| `lambda` | `0.01` | > 0 | Damping of the least squares Jacobian inverse |
| `jinv_method` | `svd` | `svd`, `ldlt` | `svd` selective adaptive damping, `ldlt` constant damping (faster) |
| `max_linear_velocity` / `_acceleration` / `_jerk` | `0.1` m/s, `0.5`, `5.0` | | Per-axis twist clamp and Ruckig limits, linear |
| `max_angular_velocity` / `_acceleration` / `_jerk` | `0.5` rad/s, `2.0`, `20.0` | | Same, angular |
| `kp_linear`, `kp_angular` | `10.0` 1/s | ≥ 0, `kp·dt < 1` | Drift correction gains; 10 to 20 is plenty |
| `max_correction_linear`, `max_correction_angular` | `0.01` m/s, `0.05` rad/s | ≥ 0 | Norm clamp of the correction twist |
| `max_tracking_error` | `0.1` rad | > 0 | Max. `|q_cmd - q_meas|` per joint before `ERROR`. Set 3 to 5× the largest lag at full speed; the impedance instance uses 1.5 |
| `joint_velocity_scale` | `0.2` | (0, 1] | Fraction of the URDF velocity limits used |
| `joint_limit_zone` | `0.2` rad | > 0 | Slow-down zone before a position limit; must exceed the braking distance. Increase it if *"clamped to its hard position limit"* appears |
| `joint_limit_margin` | `0.02` rad | ≥ 0 | Stop this far before the limit |
| `max_increment_linear`, `max_increment_angular` | `0.003` m, `0.0524` rad | > 0 | Per-axis clamp of one step |
| `chain_to` | `""` | | Downstream controller, empty drives the hardware |

### Chained

`robotarm_bringup` runs two instances: `cartesian_jog_controller` into `ff_controller` and `cartesian_jog_controller_impedance` into `cartesian_impedance_controller`. Same topics and limits. The acceleration written downstream is the backward difference of the commanded velocity, smooth because Ruckig limits the Cartesian jerk. If the jog controller stops, the impedance controller keeps holding the last reference.

### Lifecycle

- `on_configure`: parameters, kinematic model, buffers, both subscriptions.
- `on_activate`: reads the joint state (all joints or fail), commands it with velocity 0, `x_ref = FK(q_cmd)`, resets Ruckig, the twist and pending increments. A message received while inactive is never replayed.
- `on_deactivate`: nothing. `on_cleanup` destroys the subscriptions.

### Safety

| Case | Handling |
|---|---|
| `max_i |q_cmd - q_meas| > max_tracking_error` (blocked arm, collision, drive fault, frozen state) | `ERROR`, no debounce |
| Jacobian or FK failure, Ruckig error | `ERROR` |
| State read miss (lock contention) | Keep last value, warning |
| Joint space clipping, hard position clamp, dropped increment | Continue, warning |

Never recover by setting `q_cmd = q_meas`: that hides exactly what should be caught.

### Limitations

- No explicit singularity slowdown (velocity pre-scaling already slows as $J^+$ grows); adaptive damping planned.
- A frame switch while translating and rotating drops the $\omega \times v$ term (small acceleration jump).
- Increments: no cap on the outstanding distance; overlapping rotations about different axes are off by about $\tfrac12\theta_1\theta_2$; DLS shortfall about 0.5 % with `lambda = 0.01`.
- Per-axis twist clamp: a diagonal can reach $\sqrt3\times$ the per-axis speed.
- Joint acceleration and jerk are not strictly bounded.
- The 250 ms timeout is hard-coded. Cartesian limits are not validated.

## JointStreamController

Follows a stream of joint targets (teleoperation, leader arm) with a jerk-limited joint space Ruckig trajectory. The latest message replaces the target, the arm stops exactly at the last target, and the speed can be scaled at runtime. It knows nothing about the URDF: joints and limits are parameters.

### Interfaces

| Type | Name | Notes |
|---|---|---|
| Command | `<joint>/position`, `/velocity` | Or the downstream reference when chained (acceleration is Ruckig's own) |
| State | `<joint>/position`, `/velocity` | |
| Topic | `~/commands` (`std_msgs/Float64MultiArray`) | One target in rad per joint, in `joints` order. Wrong size or non-finite values are dropped |
| Service | `~/scale_speed` (`robotarm_interface/SetFloat64`) | Speed scale in (0, 1], scales velocity, acceleration and jerk as $k, k^2, k^3$; reset to 1 on activation |

No watchdog: when the sender stops, the arm arrives at the last target and stands still.

```bash
ros2 topic pub --once /joint_stream_controller/commands std_msgs/msg/Float64MultiArray \
  "{data: [0.0, -1.0, 1.0, 0.0, 0.5, 0.0]}"   # check against the joint limits
ros2 service call /joint_stream_controller/scale_speed robotarm_interface/srv/SetFloat64 "{data: 0.5}"
```

### Parameters

| Parameter | Default | Meaning |
|---|---|---|
| `joints` | `[]` | Joint names, not empty |
| `max_velocity`, `max_acceleration`, `max_jerk` | `1.5`, `2.0`, `2.0` | Ruckig limits for all joints (not validated). The velocity has to fit the slowest joint; higher acceleration and jerk follow a moving target more closely |
| `sync_joints` | `false` | `true`: all joints arrive together (`Synchronization::Time`) |
| `chain_to` | `""` | Downstream controller, empty drives the hardware |

`robotarm_bringup` chains it to `ff_controller` only; following joint targets through the Cartesian impedance didn't track well.

### Safety and limitations

- Targets are **not** checked against the joint limits; only the drive limits stop a joint.
- No tracking check: a blocked arm, drive fault or frozen state is not detected.
- Ruckig error or a state read miss on the seeding cycle: `ERROR`.
- The arm lags a moving target by design (target velocity 0).
- Switching between jog and stream while moving stops hard (both start from the measured position with velocity 0). Switch at rest.
- No malloc counter test yet.

## CartesianImpedanceController

Torque controller holding the arm by its rigid body model. Two modes, selected at configure:

- **`gc`**: gravity compensation, joint damping and a breakaway hold (virtual static friction). The arm floats and can be guided by hand.
- **`impedance`**: the TCP is a mass-spring-damper attached to a reference pose from a chained upstream; without one the activation pose is held.

$$
\tau = g(q) + M(q)\,\ddot q_d + C(q,\dot q)\,\dot q + J^T(q)\,(F_{spring} + F_{damper}) - D_j\,(\dot q - \dot q_d) + \tau_{limit}
$$

$F_{spring} = -K e$, $F_{damper} = -D(q)\,\dot e$. $D(q)$ follows each cycle from one damping ratio $\zeta$ and the apparent mass, so every TCP mode has the same $\zeta$ in every pose. The damping each joint feels can be capped per joint. In both modes a joint limit protection keeps every term from pushing into a limit, and the torque is ramped in over 1 s, rate limited and clamped.

| | `gc` | `impedance` |
|---|---|---|
| Gravity $g(q)$, limit protection, ramp, rate limit, clamp | ✔️ | ✔️ |
| Joint damping | $-D_j\,\dot q$ | $-D_j\,(\dot q - \dot q_d)$ |
| Breakaway hold | ✔️ | ❌ |
| Dynamics feedforward, Cartesian spring and damper | ❌ | ✔️ |
| `friction_velocity` written | 0 | $\dot q_d$ |

`robotarm_bringup` loads both as `gc_controller` and `cartesian_impedance_controller`. A zero stiffness on an axis also gives zero Cartesian damping there (e.g. zero rotational stiffness: free wrist, braked by `joint_damping` only).

### Interfaces

| Type | Name | Notes |
|---|---|---|
| Command | `<joint>/effort`, `/friction_velocity` | `friction_velocity` tells `moteus_interface` which velocity to compensate friction for |
| State | `<joint>/position`, `/velocity`, `/effort` | Effort seeds the start ramp |
| Reference (exported) | `<name>/<joint>/position`, `/velocity`, `/acceleration` | Read in `impedance` only. Any upstream writing these works, e.g. a `joint_trajectory_controller` |

References are NaN after activation. A NaN position holds the last value (the measured pose at first), NaN velocity or acceleration count as 0.

### Parameters

Read in `on_configure`; violations fail configuration, parameters of the other mode are ignored with a warning. Per joint arrays in URDF order.

| Parameter | Default | Mode | Meaning |
|---|---|---|---|
| `mode` | `gc` | | `gc` or `impedance` |
| `torque_scale` | `1.0` | both | Fraction of the URDF effort limits used as clamp, (0, 1] |
| `torque_rise_time` | `0.0` s | both | Min. time from 0 to the limit; a backstop, keep it at a few ms (0.03 s made the wrist oscillate at 27 Hz) |
| `joint_damping` | required | both | $D_j$ per joint. The only damping in `gc`; keep it small in `impedance` or every mode is overdamped ([task space inertia](../../docs/dynamics/task_space_inertia.md)) |
| `joint_limit_zone` | required | both | Protection zone per joint, < half the range, 0 disables. Must exceed the braking distance (not checked) |
| `joint_limit_push` | `0.0` | both | Outward push at the limit as a fraction of `effort`, [0, 1] |
| `hold_stiffness`, `hold_breakaway_torque` | required | `gc` | Breakaway hold per joint; 0 stiffness disables, torque ≤ `effort` |
| `cartesian_stiffness_frame` | `base` | `impedance` | `base` or `tcp` (rotated with the reference orientation). Runtime |
| `cartesian_linear_stiffness` | required | `impedance` | Diagonal $[x, y, z]$ in N/m, ≤ `max_linear_stiffness`. Runtime |
| `cartesian_angular_stiffness` | required | `impedance` | Diagonal in N·m/rad, ≤ `max_angular_stiffness`. Runtime |
| `max_linear_stiffness`, `max_angular_stiffness` | `0.0` | `impedance` | Upper bounds, > 0 |
| `cartesian_damping_ratio` | `0.0` | `impedance` | $\zeta$ for every mode. 0.5 is validated on the arm (about 16 % overshoot) and holds for any $K$ |
| `max_joint_damping` | `[]` | `impedance` | Cap of the total damping per joint, each ≥ `joint_damping`, empty disables. Axis 1 and 4 to 6 below their measured oscillation onset, axis 2 and 3 above their workspace maximum. Keep above $K_{q,ii} \cdot T$; if a capped joint rings, lower the stiffness |
| `max_spring_force`, `max_spring_moment` | `0.0` | `impedance` | Norm limits of the spring wrench, > 0. Keep the moment below the wrist effort |
| `lambda` | `0.01` | `impedance` | Regularization of the inverse apparent mass near singularities |
| `jinv_method` | `svd` | | Unused |

**Runtime stiffness.** The stiffness and its frame can be set while running. A set is validated like at startup and takes effect in the next cycle, without a ramp ($\Delta K \cdot e$ steps the force, bounded by the spring limits). Set the frame and its values in one `set_parameters_atomically` call.

```bash
ros2 param set /cartesian_impedance_controller cartesian_linear_stiffness "[500.0, 500.0, 300.0]"
```

### Safety

| Case | Handling |
|---|---|
| RNEA, FK or Jacobian failure, NaN torque | `ERROR` |
| Wrong or jumping reference | Spring bounded by `max_spring_*`, limits protected |
| Torque step | Rate limited, warning |
| Too much damping on a light joint | Capped per joint, still dissipative |
| Joint at its limit | Mode torque towards it scaled to 0, pushed out |

Post-processing order: sum, 1 s start ramp from the measured effort, rate limit, clamp. The clamp is the final guarantee.

### Limitations

- No inertia shaping (needs a force/torque sensor or an observer).
- Friction the model misses still causes lag and a dead band ($e \approx F/K$); `gc` gets no friction compensation.
- Coriolis uses the measured velocity, not $\dot q_d$.
- A runtime stiffness change steps the spring force; no blending yet.
- The damping cap bounds only the diagonal of $J^T D J$, is in joint space while the wrist is a differential, and was measured for 500 Hz pipelined.
- Uses the deprecated `on_export_reference_interfaces()`. Start ramp 1 s, hard-coded.

## FeedforwardController

Chainable, between a position controlled upstream and the moteus position loops. Passes position and velocity through and adds the inverse dynamics of the reference:

$$
\tau_{ff} = \text{RNEA}(q_d, \dot q_d, \ddot q_d)
$$

The moteus PID then only corrects the model error, so it runs with much lower gains (less belt resonance excitation and encoder noise, see [docs/motor_cfg](../../docs/motor_cfg/README.md)). Computed from the reference only, so no extra feedback path. Friction and ripple are compensated separately in `moteus_interface`.

| Type | Name | Notes |
|---|---|---|
| Command | `<joint>/position`, `/velocity`, `/torque_ff` | PVC mode |
| State | `<joint>/position`, `/effort` | Only read on activation |
| Reference (exported) | `ff_controller/<joint>/position`, `/velocity`, `/acceleration` | NaN handling like the impedance controller; without an upstream it holds the activation pose |

Upstreams: the jog and stream controllers (`chain_to: "ff_controller"`) or a stock `joint_trajectory_controller` with `command_joints: [ff_controller/axis1, ...]` and `command_interfaces: [position, velocity, acceleration]` (needs trajectories with accelerations, else the inertia feedforward steps at every waypoint).

| Parameter | Default | Meaning |
|---|---|---|
| `torque_scale` | `1.0` | Clamp as a fraction of the URDF effort (`moteus_interface` clamps again) |
| `torque_rise_time` | `0.0` s | Rate limit, 0 disables |
| `ramp_start` | `zero` | Start of the 1 s ramp, read on every activation. `zero` coming from position control (the drive PID holds the load), `measured` coming from gc or impedance (fails if not finite). The `mode_manager` sets it |

**Switching.** The controller manager restarts a chainable controller when its first upstream is activated or its last deactivated in a separate request, which resets the feedforward to 0 and axis 2 sags. So switch `ff_controller` together with its upstream in one request, change upstreams in one request, and keep `hold_controller` as upstream while no motion controller runs.

## HoldController

Chained upstream that holds the pose measured at activation. `robotarm_bringup` runs it as `hold_controller` into `ff_controller` in `ARMED` and between position modes, so `ff_controller` is never restarted.

| Parameter | Meaning |
|---|---|
| `joints` | Joint names, in the downstream's reference order, not empty |
| `chain_to` | Downstream controller, e.g. `ff_controller`, not empty |

Claims `<chain_to>/<joint>/position`, `/velocity`, `/acceleration`, reads `<joint>/position` on activation only (fails if missing or not finite), and writes the latched pose with velocity and acceleration 0 every cycle. Activate it in the same request as `ff_controller` or the one that deactivates the previous upstream.
