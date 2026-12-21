# moteus_interface

ros2_control `SystemInterface` plugin (`moteus_interface/MoteusInterface`) for [mjbots moteus](https://github.com/mjbots/moteus) drives, talking CAN-FD through the official [fdcanusb](https://mjbots.com/products/fdcanusb) adapter with a custom real-time transport.

Unofficial, not affiliated with mjbots. Runs this arm day to day; treat it as a reference implementation, not a drop-in library.

- Per joint command interfaces `position`, `velocity`, `torque_ff`, `effort`, `friction_velocity`, state interfaces `position`, `velocity`, `effort`
- Position/velocity mode (PVC) and torque mode (TC), selected per joint by the claimed interfaces
- `identity` and `differential` transmissions
- Per-actuator Coulomb + viscous friction compensation from the URDF `<dynamics>`
- Online learning of rotor-angle torque ripple, saved to YAML
- `strict_sequential` or `pipelined` execution, communication watchdog, optional timing CSV
- Homing from a secondary absolute encoder per joint (project specific)

## Build

```bash
colcon build --packages-select moteus_interface
colcon test --packages-select moteus_interface && colcon test-result --verbose
```

- The moteus C++ library is fetched by CMake (`FetchContent`, pinned to `cpp/v1.0.0`, commit `d38a253`), so the first build needs network access.
- Builds as `Release` unless `CMAKE_BUILD_TYPE` is set.
- `-DMOTEUS_TRANSPORT_DEBUG=ON` logs every missing reply and the raw fdcanusb lines of each bad cycle.
- Tests (gtest, no hardware): `test_command_mode`, `test_transmissions`, `test_mode_switch`, `test_transport_diagnostics`, `test_friction`, `test_ripple`. `failure_rate_test.py` is a standalone simulation of the watchdog filter.
- The user running `ros2_control_node` needs read/write access to `/dev/fdcanusb` (udev rule or group; none ships here).

> [!WARNING]
> Every drive needs its default trajectory limits disabled:
> ```
> conf set servo.default_velocity_limit nan
> conf set servo.default_accel_limit nan
> conf write
> ```
> Otherwise switching from torque mode back to `IDLE` or PVC gives a large torque spike towards the pose where torque mode started, up to a drive fault. This is not checked at startup. See [setpoint resync](#setpoint-resync). The arm's drive configs are in [docs/motor_cfg](../../docs/motor_cfg/README.md).

## Usage

```xml
<ros2_control name="moteus_hardware_system" type="system">
  <hardware>
    <plugin>moteus_interface/MoteusInterface</plugin>
    <param name="friction_smoothing_velocity">0.02</param>  <!-- only if a joint has friction -->
    <param name="friction_max_fraction">0.1</param>
  </hardware>
  <joint name="axis1">
    <command_interface name="position"/>
    <command_interface name="velocity"/>
    <command_interface name="torque_ff"/>
    <command_interface name="effort"/>
    <command_interface name="friction_velocity"/>
    <state_interface name="position"/>
    <state_interface name="velocity"/>
    <state_interface name="effort"/>
    <param name="encoder_offset">0.0</param>
  </joint>
  <transmission name="axis1_transmission">
    <plugin>identity</plugin>
    <joint name="axis1"/>
    <actuator name="axis1_motor"/>
    <param name="axis1_motor.can_id">1</param>
    <param name="axis1_motor.gear_ratio">-6</param>
  </transmission>
</ros2_control>
```

All five command and three state interfaces are required on every joint, in this order. The kinematic URDF joint needs a positive `<limit effort>`; `<dynamics friction damping>` is optional.

```yaml
moteus_hardware_system:          # must match the <ros2_control> name
  ros__parameters:
    execution_mode: "pipelined"
    timeout_transport_us: 2000
    time_transport: false
    hw_diagnostics: false
    transport:
      usb_device: "/dev/fdcanusb"
```

Ripple parameters live in a separate file under the same component name. `robotarm_bringup` passes `config/ripple/ripple.yaml` from the source tree and sets `ripple.state_file` to the same path.

## Configuration

### URDF

| Where | Name | Required | Meaning |
|---|---|:---:|---|
| joint `<param>` | `encoder_offset` (rad) | yes | Joint-space trim of the secondary encoder homing |
| URDF `<limit>` | `effort` (Nm) | yes, > 0 | Clamp for `torque_ff` (the joint limiter doesn't know that interface); scales the friction and ripple clamps. `effort` itself is not clamped here |
| URDF `<dynamics>` | `friction` (Nm), `damping` (Nm·s/rad) | no, ≥ 0 | Coulomb and viscous friction, measured moving the joint alone |
| transmission `<param>` | `<actuator>.can_id` | yes | CAN ID of the drive |
| transmission `<param>` | `<actuator>.gear_ratio` | yes, ≠ 0 | Rotor revs per output rev, negative if encoder 0 turns opposite. Only used by the ripple learner |
| differential `<param>` | `joint1_encoder_actuator`, `joint2_encoder_actuator` | differential only | Which actuator board each joint's secondary encoder is wired to; must name both actuators once |
| `<hardware>` `<param>` | `friction_smoothing_velocity` (rad/s) | if any friction | `v_s` in `tanh(v / v_s)`, > 0 |
| `<hardware>` `<param>` | `friction_max_fraction` | if any friction | Clamp as a fraction of the effort limit, `[0, 1]`, 0 disables |

Any missing required value fails `on_init()`.

### ROS parameters

| Name | Default | Meaning |
|---|---|---|
| `execution_mode` | `auto` | `auto`/`strict_sequential` or `pipelined`, see [read/write cycle](#readwrite-cycle) |
| `timeout_transport_us` | `0` | Cycle timeout. Must be > 0 in `strict_sequential`; 0 in `pipelined` only warns |
| `time_transport` | `false` | Record `TransportTiming`, written to CSV on deactivate |
| `hw_diagnostics` | `false` | Export the drive's position loop terms (read in `on_init()`, needs a reload) |
| `transport.usb_device` | `/dev/fdcanusb` | Serial device of the adapter |

### Ripple parameters

Common, prefix `ripple.`:

| Name | Default | Meaning |
|---|---|---|
| `learning_enabled` | `true` | `false` keeps compensating but stops learning |
| `hats` | `15` | Load hat functions, ≥ 2 |
| `spread` | `3.0` | Knots at `limit · sinh(spread · u) / sinh(spread)`; higher puts more near zero load |
| `time_constant` | `30.0` s | Learning time in which the weights settle |
| `bias_time_constant` | `0.5` s | Tracker of the slow, non-periodic error |
| `load_cutoff` | `0.5` Hz | 2nd order Butterworth on the drive torque that schedules the load table |
| `f_lo` | `1.0` Hz | Lower end of the learning band |
| `f_fade_start`, `f_fade_end` | `25`, `50` Hz | Each order's compensation fades out between these ripple frequencies |
| `max_fraction` | `0.05` | Clamp as a fraction of the actuator effort limit |
| `lead_time` | `0.0` s | Rotor angle lead for the command to torque delay |
| `state_file` | `""` | Where the state is written on deactivate; empty saves nothing |

Per actuator, prefix `ripple.<actuator>.`:

| Name | Default | Meaning |
|---|---|---|
| `orders` | none | Orders per mechanical rotor rev. No `orders` means no ripple compensation |
| `can_id` | actuator's | Check only; a mismatch fails configuration |
| `f_hi` | `10.0` Hz | Upper end of the learning band, > `f_lo` |
| `coefficients`, `learned_time`, `config_hash` | written by the learner | Weights `[hat][order][sin, cos]` in Nm. A hash mismatch (orders, hats, spread, gear ratio, effort limit) discards the state |

Invalid values fail `on_configure()`. The sample time is the controller manager's update period.

### Actuator state interfaces

Prefixed with the actuator name, e.g. `axis2_motor/rotor_position`. Not in the URDF, so only visible in `dynamic_joint_states`.

| Interface | Exported | Meaning |
|---|---|---|
| `rotor_position` (rad) | always | Rotor angle from `kEncoder0Position`, feeds the ripple learner |
| `torque_ff` (Nm) | always | Torque sent to the drive: controller + friction + ripple, 0 in `IDLE`. A broadcaster sees the previous cycle's value |
| `pid_p`, `pid_i`, `pid_d` (Nm) | `hw_diagnostics` | Drive position loop terms (`kPositionKp/Ki/Kd`), `NaN` if missing. Enlarges every reply, keep off normally |

## Behaviour

### Modes and switching

| Claimed on a joint | Mode | Sent to the drive |
|---|---|---|
| any of `position`, `velocity`, `torque_ff` | `PVC` | Position mode with position, velocity, feedforward torque; drive PD active |
| `effort`, optionally `friction_velocity` | `TC` | Position mode with `kp_scale`, `kd_scale`, `ilimit_scale` = 0; torque only |
| nothing | `IDLE` | `NaN` position, 0 velocity and torque: hold the current set point |

- The groups are exclusive per joint, so a torque controller holding `effort` can't be surprised by another controller claiming `position`. That's why PVC feedforward is a separate `torque_ff`.
- `friction_velocity` only tells the friction compensation the intended velocity; alone it is rejected.
- A `differential` pair must claim the exact same interfaces on both joints.
- `prepare_command_mode_switch()` validates against the claims after the switch and rejects the whole switch with a log line per joint. `perform_command_mode_switch()` resets new claims to safe values (`NaN` position, 0 otherwise) and sets the actuator modes.

Examples: `axis1/position` + `axis1/torque_ff` ok, `axis1/position` + `axis1/effort` rejected, `axis5/position` alone on the wrist rejected.

### Setpoint resync

All modes are sent as moteus position mode, so the drive's internal set point survives a TC session. Back in PVC or IDLE the position loop would pull to that old pose. The first PVC/IDLE frame after a mode change therefore sends the last measured position, repeated until a reply confirms it. This only works with the default velocity and accel limits at `nan`, otherwise the position becomes a trajectory target starting from the stale set point.

### Read/write cycle

Per cycle, each actuator gets one frame built from its mode. The joint commands go through the transmission, `NaN` velocity/torque become 0, friction and ripple compensation are added to the torque in PVC and TC, and rad becomes rev. `torque_ff` is clamped to the joint effort limit. The send order rotates every cycle so the "sent last, least slack" slot moves around the joints. While configured but not active, every cycle sends `MakeStop()`.

| `execution_mode` | Behaviour |
|---|---|
| `strict_sequential` (default) | `write()` sends and blocks for all replies up to `timeout_transport_us` |
| `pipelined` | `read()` collects the previous cycle's replies (200 µs allowance) and sends the new commands; `write()` does nothing. Commands and state are one cycle apart |

Reply latency of a moteus is usually 200 to 300 µs but sometimes 600 to 800 µs, when the drive is busy with its control interrupt. This jitter, not the transport, sets the practical rate ceiling. Lowering the drive PWM frequency frees CPU for CAN.

### Friction compensation

```
tau = clamp(coulomb · tanh(v / v_s) + viscous · v, ±friction_max_fraction · effort_limit)
```

| Transmission | coulomb, viscous per actuator | clamp |
|---|---|---|
| `identity` | joint value | joint value |
| `differential` | `(joint1 + joint2) / 4` | `(joint1 + joint2) / 2` |

The velocity is the intended one, never the measured one: the `velocity` command in PVC (no compensation without it), `friction_velocity` in TC (0 = none, e.g. gravity comp), none in IDLE. It goes through the transmission like a command (`v_a = v_1 + v_2`, `v_b = v_1 - v_2`).

- Added after the `torque_ff` clamp, so the total can exceed the effort limit by the friction clamp. Keep `servo.max_current_A` above that.
- Added after everything a controller does: controller ramps from the measured torque briefly count it twice.
- A blocked joint with a moving reference gets up to `coulomb` in the reference direction.
- Values per actuator are logged at startup.

### Torque ripple compensation

Learns the rotor-angle-locked ripple per actuator (orders 20/36/40 on the LA8308 axes, 14/24/28 on the wrist) online and feeds it forward. Derivation in [docs/LMS.md](../../docs/LMS.md), offline analysis in [analysis/](../../analysis/README.md).

- **Model**: `sin(r·q_r)` and `cos(r·q_r)` per order `r` of the rotor angle, weights interpolated over `hats` load hats on sinh-spaced knots. Load is the drive torque low-passed at `load_cutoff`.
- **Compensation** (PVC and TC): evaluated at the rotor angle advanced by `lead_time`, faded per order between `f_fade_start` and `f_fade_end`, clamped to `max_fraction`, added after friction.
- **Learning** (on each reply): error = drive torque - sent feedforward - bias, normalized LMS step on the two active hats. Only when the actuator is in PVC, replied, has no pending resync and fault 0; `|a_ref| ≤ 0.5·|v_ref|`; the order's ripple frequency is in `[f_lo, f_hi]`; the prediction is below the clamp.
- **Persistence**: written atomically to `state_file` on `on_deactivate()` (also via `on_shutdown()`), not on `on_error()`. Commit `config/ripple/ripple.yaml` after a good session.

### Watchdog and faults

- Fault code 1 to 95 in a reply: `read()` returns `ERROR` at once. Codes ≥ 96 are active limits (e.g. 99 = `max_current_A`), logged as a throttled warning.
- Per actuator: `ERROR` after 3 consecutive missed replies or a filtered miss rate > 10 % (EMA, α = 0.01). Single misses only show in the throttled transport summary.
- During `on_configure()` any missed reply is fatal.
- `on_error()` sends `MakeBrake()` (phases shorted, damps a falling arm) and leaves the component unconfigured. `on_deactivate()` sends `MakeStop()`, then writes the timing CSV and the ripple state.

### Secondary encoder homing

Project specific: each joint has its own absolute output encoder wired into one of its drives. On every `on_configure()` the interface:

1. Sends `MakeStop()` to each drive one at a time (10 ms timeout each, batching lost replies) with `kEncoder1Position` as an extra `int16` register. Any missing reply aborts.
2. Lets each transmission compute actuator positions from `remainder(encoder - encoder_offset / 2π, 1.0)`, passthrough for `identity`, sum/difference for `differential`.
3. Sends `MakeOutputExact` per drive, again one at a time, then a batched `MakeStop()`.

With a standard moteus homing setup, remove this step.

## Transport

`TransportUSB` is this package's own real-time transport for the official fdcanusb. Its design and parts of its code, such as the fdcanusb line protocol and CAN frame encoding and parsing, are based on the moteus fdcanusb transport (around `cpp/v1.0.0`). The moteus library itself is used only for building and parsing frames.

| | Stock moteus transport | `TransportUSB` |
|---|---|---|
| Threading | Background event loop thread, callbacks | Synchronous on the ros2_control thread |
| Timing | Several self-extending wait windows | One deadline per call, `ppoll()` |
| Buffers | `snprintf`, heap | Fixed 4 KB buffers, table hex coding |
| Retries, CRC, UART | Yes | No |
| Backends | fdcanusb, SocketCAN, UART | fdcanusb only (a `Transport` base exists) |
| Instrumentation | None | `TransportTiming` (CSV), `TransportDiagnostics` (expected, received, stale, rejected frames) |

The wire format (`can send ...` / `rcv ...`, `0x50` DLC padding) is unchanged. The transport does not follow upstream changes; a protocol change needs a manual update.

## Limitations

- fdcanusb only, no SocketCAN, no retries or checksums.
- The drive trajectory limit setting is not checked.
- Ripple state since the last deactivate is lost after `on_error()` or a crash.
- `package.xml` has a `TODO` description.

## License

MIT, see [LICENSE](../../LICENSE). Uses the [mjbots/moteus](https://github.com/mjbots/moteus) C++ library (Apache-2.0, © mjbots Robotic Systems, LLC) for frame construction and parsing; `TransportUSB` reuses ideas and parts of the code of its fdcanusb transport. Not affiliated with or endorsed by mjbots.
