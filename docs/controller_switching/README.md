# Controllers and how to switch them

For clients of the arm (e.g. a GUI). **Clients don't switch controllers or the hardware themselves**: they request a mode from `mode_manager`. Source of truth: `robotarm_bringup/robotarm_bringup/modes.py`, `robotarm_bringup/config/controllers.yaml`, `robotarm_bringup/launch/controllers.launch.py`. Controller internals: [robotarm_controllers](../../src/robotarm_controllers/README.md).

## Modes

`mode_manager` runs in every launch (hardware, mock, sim) and is the only node that switches controllers and the hardware state.

| Interface | Type | Use |
|---|---|---|
| `/mode_manager/set_mode` | `robotarm_interface/srv/SetMode` | `target.mode` = a `RobotarmMode` constant. Returns `success`, `message` (reason), `mode` (actual mode afterwards) |
| `/mode_manager/state` | `robotarm_interface/msg/ModeState` | `mode`, `available` (requestable now, incl. the current one), `switching`. Latched: subscribe reliable + transient local |

```bash
ros2 service call /mode_manager/set_mode robotarm_interface/srv/SetMode "{target: {mode: 1}}"  # ARMED
ros2 topic echo /mode_manager/state
```

| # | Mode | Hardware | Active controllers | Arm | Commands go to |
|---|---|---|---|---|---|
| 0 | `LIMP` | inactive | none | Unpowered, limp | |
| 1 | `ARMED` | active | `ff_controller` + `hold_controller` | Position hold with feedforward | |
| 2 | `JOINT_STREAM` | active | `ff_controller` + `joint_stream_controller` | Position controlled | `joint_stream_controller` |
| 3 | `CARTESIAN_JOG` | active | `ff_controller` + `cartesian_jog_controller` | Position controlled | `cartesian_jog_controller` |
| 4 | `TRAJECTORY` | active | `ff_controller` + `joint_trajectory_controller` | Position controlled | `joint_trajectory_controller` |
| 5 | `GRAVITY_COMP` | active | `gc_controller` | Floats, hand guiding | |
| 6 | `IMPEDANCE` | active | `cartesian_impedance_controller` | Compliant hold of the activation pose | its stiffness parameters |
| 7 | `IMPEDANCE_JOG` | active | `cartesian_impedance_controller` + `cartesian_jog_controller_impedance` | Compliant jogging | `cartesian_jog_controller_impedance` |
| 8 | `EMERGENCY_OFF` | finalized | whatever was active, nothing reaches the drives | Drives off, only a firmware restart recovers | |
| 10 | `STOPPED` | active | none | Drives hold on their own PID, no feedforward | |
| 254 | `FAULT` (reported) | active | anything that is no mode | Cleaned up to `STOPPED` within 0.2 s | |
| 255 | `UNKNOWN` (reported) | | | Controller manager not reachable yet | |

- Any available mode can be requested from any mode; the manager does the steps in between. `LIMP` drops the arm wherever it is.
- `available` lists a mode only if its controllers are loaded and the hardware is usable; a request for another mode fails with the reason.
- `mode` is read from the controller manager. Anything that is no mode (a controller stopped on error, a manual switch) is reported as `FAULT`, then cleaned up to `STOPPED`. Follow `/mode_manager/state` rather than assume a mode stayed in effect.
- `ARMED` from `STOPPED` lifts the arm slightly for a moment (the drive integrators already carry the load when the feedforward comes in).
- A request during another one is rejected, not queued, except:
  1. `EMERGENCY_OFF`: never rejected, aborts anything running, afterwards every request is rejected.
  2. `STOPPED`: aborts a running request at its next step, then runs. Other requests are rejected while a stop is pending. A stop from `LIMP` leaves the drives limp.

### How the manager switches

1. Activates `moteus_hardware_system` if needed (it starts inactive, and controllers can't activate on inactive hardware).
2. Sends **one** strict switch request: deactivate what isn't in the target, activate what's missing. A controller in both modes (`ff_controller` between position modes) is not touched. The hardware validates the final state, so position ↔ effort works in one step.
3. Deactivates the hardware for `LIMP`. If the switch fails after activating the hardware, it goes back to `LIMP`.

`ros2 control switch_controllers` still works for debugging; the manager then reports what it finds.

## Controllers

All are spawned **inactive** except `joint_state_broadcaster`. `joint_state_broadcaster_hires` (500 Hz) is defined but not spawned; the [robotarm_tools](../../src/robotarm_tools/README.md) recorder activates it on demand. Only `ff_controller`, `gc_controller` and `cartesian_impedance_controller` touch the hardware.

| Name | Plugin | Claims |
|---|---|---|
| `joint_state_broadcaster` | stock | state only, `/joint_states` |
| `ff_controller` | `FeedforwardController` | `position`, `velocity`, `torque_ff`; exports references |
| `joint_stream_controller`, `cartesian_jog_controller`, `joint_trajectory_controller` (stock), `hold_controller` | | references of `ff_controller` |
| `gc_controller` | `CartesianImpedanceController`, mode `gc` | `effort` |
| `cartesian_impedance_controller` | `CartesianImpedanceController`, mode `impedance` | `effort`; exports references |
| `cartesian_jog_controller_impedance` | `CartesianJogController`, `chain_to: cartesian_impedance_controller` | references of `cartesian_impedance_controller` |

```
hold / joint_stream / cartesian_jog / joint_trajectory ─► ff_controller ─(position, velocity, torque_ff)─► hardware
cartesian_jog_controller_impedance ─► cartesian_impedance_controller ─(effort)─► hardware
```

Why the modes are exclusive: upstreams of `ff_controller` claim the same references; `gc_controller` and `cartesian_impedance_controller` claim the same `effort`; and the hardware rejects `effort` together with `position`/`velocity`/`torque_ff` on a joint. The controller manager runs `strictness: strict`, so an invalid request changes nothing.

Chaining rules (the manager follows them, clients don't have to):

- One upstream per chainable controller at a time. An upstream can only activate with or after its downstream; the downstream deactivates together with its upstream.
- `ff_controller` restarts when it gains its first or loses its last upstream, which ramps the feedforward from 0 and the arm sags. So it never runs without an upstream: `hold_controller` in `ARMED`, and upstreams are swapped in one request.
- Without an upstream, `ff_controller` and `cartesian_impedance_controller` hold their activation pose. The impedance controller has no standalone target input by design; new targets only come from a chained upstream.

## Inputs

Names are relative to the controller, so direct and chained instances have the same interface.

| Controller | Name | Type | Notes |
|---|---|---|---|
| `joint_stream_controller` | `~/commands` | `std_msgs/Float64MultiArray` | 6 target positions in rad, `axis1` to `axis6` |
| | `~/scale_speed` (service) | `robotarm_interface/SetFloat64` | (0, 1], else `success = false` |
| `cartesian_jog_controller`, `cartesian_jog_controller_impedance` | `~/twist_cmds` | `geometry_msgs/TwistStamped` | `frame_id` empty/base link = base, `tcp` = tool. Repeat a non-zero twist at > 4 Hz, zeroed after 250 ms |
| | `~/increment_cmds` | `robotarm_interface/CartesianIncrement` | Relative TCP step, same frames |
| `joint_trajectory_controller` | `~/follow_joint_trajectory` (action) | `control_msgs/FollowJointTrajectory` | All six joints. Include accelerations, else the feedforward jumps at each waypoint. Aborted on tracking error beyond the `constraints` |
| `cartesian_impedance_controller` | stiffness parameters | ROS parameters | See below. No topics or services |
| `gc_controller`, `ff_controller` | | | None (`gc_controller` rejects stiffness sets) |

Renamed earlier: `teleop_controller` → `joint_stream_controller` (topics move with it); gravity compensation moved from `cartesian_impedance_controller` to `gc_controller` (the old name is now the Cartesian impedance); position controllers need `ff_controller` in the same request. All handled by `mode_manager`.

## Runtime stiffness

Parameters on `/cartesian_impedance_controller`, always holding what the controller uses.

| Parameter | Type | Runtime | Meaning |
|---|---|---|---|
| `cartesian_stiffness_frame` | string | yes | `base` (fixed base axes) or `tcp` (axes move with the reference tool orientation) |
| `cartesian_linear_stiffness` | double[3] N/m | yes | Along x, y, z of that frame |
| `cartesian_angular_stiffness` | double[3] N·m/rad | yes | About x, y, z |
| `max_linear_stiffness`, `max_angular_stiffness` | double | no | Per axis upper bounds |
| `cartesian_damping_ratio` | double | no | ζ; the damping follows the stiffness |

"No" parameters only act on reconfigure; treat them as read only.

- Values must be finite, in [0, limit], 3 entries; frame `base` or `tcp`. Otherwise `successful = false` with a `reason`, previous values kept. Always rejected on `gc_controller`.
- Allowed active (next cycle) or inactive (next activation); values survive deactivation and apply in both `IMPEDANCE` and `IMPEDANCE_JOG`.
- Switching the frame reinterprets the same numbers, it doesn't convert them.
- A new value acts **immediately, without blending**: with the arm off its reference, the spring force steps by ΔK · error (bounded by `max_spring_force` / `max_spring_moment`).
- Set frame and values in **one** `set_parameters_atomically` call, otherwise a cycle can run with the new frame and old values.

| Name | Type | Use |
|---|---|---|
| `/cartesian_impedance_controller/get_parameters` | `rcl_interfaces/srv/GetParameters` | Values, frame, limits |
| `/cartesian_impedance_controller/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` | Frame and values together |
| `/parameter_events` | `rcl_interfaces/msg/ParameterEvent` | Committed changes; filter `node == "/cartesian_impedance_controller"` |

```bash
ros2 param set /cartesian_impedance_controller cartesian_linear_stiffness "[500.0, 500.0, 300.0]"   # not atomic, testing only
```

### Suggested GUI behaviour

The GUI keeps **committed** (what the controller uses) and **staged** (being edited) values; only Apply sends.

| Event | Behaviour |
|---|---|
| Controller activated | `get_parameters` for frame, values, limits. Slider ranges [0, limit]. Staged = committed. Subscribe to `/parameter_events` |
| Sliders, fields, frame selector | Change staged only, within [0, limit] |
| Pending indicator | Shows staged ≠ committed |
| **Apply** | Enabled when staged ≠ committed. One `set_parameters_atomically`. Success: committed = staged. Rejected: show `reason`, keep staged. Controls disabled until the response |
| **Reset** | Staged = committed, sends nothing |
| Change from another client | Update committed; staged follows unless edits are pending (then mark the change) |
| Controller state | Editable while inactive. While `gc_controller` is active the values don't affect the arm, say so. Re-read after a reconfigure, limits may change |
| Frame change | Hint that numbers are reinterpreted, not converted |

If the step on Apply is too harsh, confirm increases while active. Smooth changes belong in the controller (not implemented).

## Client-side behaviour

- **Effort controllers** ramp their torque in over 1 s from the measured effort; the arm isn't fully held right after activation.
- **`ff_controller`**: the drive position loops hold from the first cycle, the feedforward ramps in over 1 s. `mode_manager` sets `ramp_start` to `measured` coming from an effort mode (drive integrators are empty there) and `zero` from `LIMP`, `STOPPED` or a fault (the drive PID holds the arm). Between position modes nothing ramps.
- **Upstreams** start from the measured position, so they don't jump. Commands sent before activation are not executed.
- **Error stop**: a failing controller is deactivated. When `ff_controller` or `cartesian_impedance_controller` stops, the drives hold position; when an upstream stops, its downstream holds the last reference. The leftovers are reported as `FAULT` and cleaned up to `STOPPED`.
- **Simulation** (`robotarm_mujoco/sim.launch.py`) has the same controllers and modes.
