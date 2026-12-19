# moteus_interface

A [ros2_control](https://control.ros.org/) `SystemInterface` hardware plugin for [mjbots moteus](https://mjbots.com/products/moteus-r4-11) brushless controllers, communicating over the official [mjbots fdcanusb](https://mjbots.com/products/fdcanusb) USB-to-CAN-FD adapter.

## Table of Contents

- [Overview](#overview)
- [Intended Use / Status](#intended-use--status)
- [Features](#features)
- [Installation / Build](#installation--build)
- [Usage](#usage)
- [Configuration Reference](#configuration-reference)
- [Behavior / How It Works](#behavior--how-it-works)
  - [Configuration and homing sequence](#configuration-and-homing-sequence)
  - [Command interface groups and mode switching](#command-interface-groups-and-mode-switching)
    - [Setpoint resync after a mode change](#setpoint-resync-after-a-mode-change)
  - [The read/write cycle](#the-readwrite-cycle)
  - [Execution modes: strict_sequential vs. pipelined](#execution-modes-strict_sequential-vs-pipelined)
  - [Reply-latency jitter and the effective frequency ceiling](#reply-latency-jitter-and-the-effective-frequency-ceiling)
  - [Friction compensation](#friction-compensation)
  - [Watchdog and fault handling](#watchdog-and-fault-handling)
  - [Non-standard secondary-encoder homing](#non-standard-secondary-encoder-homing)
- [Custom Transport Layer (Experimental)](#custom-transport-layer-experimental)
- [Known Limitations / Roadmap](#known-limitations--roadmap)
- [Contributing](#contributing)
- [License & Acknowledgments](#license--acknowledgments)

## Overview

`moteus_interface` is a `hardware_interface::SystemInterface` plugin that lets [ros2_control](https://control.ros.org/) drive one or more [mjbots moteus](https://github.com/mjbots/moteus) brushless controllers as regular joints, exposing `position`/`velocity`/`torque_ff`/`effort`/`friction_velocity` command interfaces and `position`/`velocity`/`effort` state interfaces per joint.

It exists because there is no official or widely-adopted ros2_control hardware interface for moteus controllers. This package was built to drive a multi-axis robot arm, using moteus's own C++ client library (`mjbots/moteus`) for constructing and parsing the moteus register-protocol frames, paired with a **from-scratch transport layer** written specifically for this project (see [Custom Transport Layer](#custom-transport-layer-experimental)).

## Intended Use / Status

This is an **experimental, community-maintained package**. It is **not affiliated with, endorsed by, or supported by mjbots**.

Honest state of things:
- It runs the author's own robot arm in day-to-day use, over USB via the official mjbots fdcanusb adapter.
- `package.xml` still has placeholder `TODO` values for the package `<description>` and `<license>` — the licensing situation is explicitly called out in [License & Acknowledgments](#license--acknowledgments).
- Only one transport implementation exists today, and it is written specifically for the official mjbots fdcanusb adapter (see [Custom Transport Layer](#custom-transport-layer-experimental)) — it is not a generic fdcanusb-protocol implementation and has not been tested against other CAN-FD adapters or clones. A `Transport` interface exists so other transports (e.g. native SocketCAN) could be added, but none currently ship in this package.
- The controller-side homing approach used here is a project-specific workaround, not a general recommendation — see [Non-standard secondary-encoder homing](#non-standard-secondary-encoder-homing).

Treat this as a working reference implementation to build on or adapt, not a polished, drop-in library.

## Features

- Implements `hardware_interface::SystemInterface` and is exported as the pluginlib plugin `moteus_interface/MoteusInterface`.
- Per-joint `position` + `velocity` + `torque_ff` + `effort` + `friction_velocity` command interfaces and `position` + `velocity` + `effort` state interfaces (exactly these, in this order, are required on every joint).
- Two selectable execution modes trading off latency vs. determinism: `strict_sequential` (blocking write+read each cycle) and `pipelined` (fire-and-forget write, read back on the next cycle).
- Command interfaces split into two mutually exclusive **groups** that select the control mode per joint: the position/velocity group (`position`, `velocity`, `torque_ff` → position-velocity control) and the torque group (`effort`, optionally with `friction_velocity` → pure torque control with the position-mode PD gains zeroed). Claims that mix both groups on a joint, or that differ between the two joints of a differential transmission, are rejected at controller-switch time — see [Command interface groups and mode switching](#command-interface-groups-and-mode-switching).
- `torque_ff` is clamped to the joint's URDF effort limit by the interface itself, since the controller_manager's joint limiter doesn't know about custom interfaces.
- Per-actuator Coulomb + viscous friction compensation from the joints' URDF `<dynamics>`, converted to actuator space by the transmission and added to the torque sent to the drive — see [Friction compensation](#friction-compensation).
- A software communication watchdog per actuator (consecutive-failure counter + exponential moving-average failure rate) that catches missed/degraded replies at the ros2_control level.
- Optional per-cycle transport timing instrumentation (`TransportTiming`) that can be dumped to CSV for offline latency analysis.
- Per-actuator state interfaces: rotor angle and the feedforward torque sent to the drive, plus optionally (`hw_diagnostics`) the drive's position loop terms, e.g. for system identification.
- A one-time, non-standard startup routine that reads a secondary/output encoder register and uses it to directly set the moteus internal absolute position estimate (`MakeOutputExact`), bypassing the standard moteus homing flow — see [Non-standard secondary-encoder homing](#non-standard-secondary-encoder-homing).
- Custom, from-scratch USB transport (`TransportUSB`) built specifically for the official mjbots fdcanusb adapter, designed for more deterministic, real-time-friendly cyclic operation than the stock moteus transport — see [Custom Transport Layer](#custom-transport-layer-experimental).

## Installation / Build

### Dependencies

From `package.xml` / `CMakeLists.txt`:

- ROS 2 (tested against a `rclcpp` / `rclcpp_lifecycle` / `hardware_interface` / `pluginlib` distribution providing `ament_cmake`).
- `hardware_interface`, `pluginlib`, `rclcpp`, `rclcpp_lifecycle` (declared `<depend>`s).
- The [mjbots/moteus](https://github.com/mjbots/moteus) C++ client library (`moteus::cpp`), pulled automatically at CMake configure time via `FetchContent` — pinned to commit `d38a25326b47077e0e5645492e9b7cb1b84d5f8e` (tagged `cpp/v1.0.0` in that repo). You do **not** need to install moteus separately; CMake fetches and builds it as part of this package's build.
- Network access at build time (for the `FetchContent` fetch of moteus), unless it's already been fetched into your colcon `build/` directory.

### Hardware

- **The official [mjbots fdcanusb](https://mjbots.com/products/fdcanusb) USB-to-CAN-FD adapter** (default device path `/dev/fdcanusb`). The custom transport in this package (see [Custom Transport Layer](#custom-transport-layer-experimental)) is written and tested specifically against this device — it is not a generic fdcanusb-protocol client and has not been validated against other CAN-FD adapters, clones, or UART-based alternatives.
- Read/write permission on that serial device for the user running `ros2_control_node` (e.g. via a udev rule granting access, or membership in the group that owns the device — mjbots documents this for the fdcanusb; this repository doesn't ship its own udev rule).

### Required drive configuration

> [!WARNING]
> Every moteus drive must have its default trajectory limits disabled:
>
> ```
> conf set servo.default_velocity_limit nan
> conf set servo.default_accel_limit nan
> conf write
> ```
>
> With either limit set, switching an actuator from a torque controller (`effort`, mode `TC`) back to `IDLE` or a position/velocity controller produces a large torque spike towards the pose at which the torque controller was started, up to a hardware fault. The interface does not check this setting, a wrong value fails silently. See [Setpoint resync after a mode change](#setpoint-resync-after-a-mode-change) for why.

Check a drive with `conf get servo.default_accel_limit` (must print `nan`, also after a power cycle). The interface's own controllers already command smooth trajectories, so the drive-side trajectory generator isn't needed. `servo.max_velocity` is a separate current derating and stays active. The drive configs of the robot arm this package was built for are in [`docs/motor_cfg`](../../docs/motor_cfg/README.md).

### Build

```bash
# from your colcon workspace root
colcon build --packages-select moteus_interface
source install/setup.bash
```

Building `moteus_interface` alone will transitively fetch and build the vendored moteus C++ library the first time.

## Usage

Declare the hardware plugin inside a `<ros2_control>` tag in your URDF/xacro. Each joint needs exactly five command interfaces (`position`, `velocity`, `torque_ff`, `effort`, `friction_velocity`, in this order) and three state interfaces (`position`, `velocity`, `effort`), plus the `encoder_offset` parameter and a positive `effort` limit on the joint's URDF `<limit>` tag (used to clamp `torque_ff`); each joint is paired with one (or, for a differential joint pair, two) actuator(s) via a `<transmission>`, which is where `can_id` is declared per actuator (and, for a `differential` transmission, `joint1_encoder_actuator`/`joint2_encoder_actuator` — see [Configuration Reference](#configuration-reference)):

```xml
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">

  <xacro:macro name="my_arm_ros2_control" params="name use_hardware:=false">
    <ros2_control name="${name}" type="system">
      <hardware>
        <xacro:if value="${use_hardware}">
          <plugin>moteus_interface/MoteusInterface</plugin>
          <!-- only needed if a joint has friction in its <dynamics> -->
          <param name="friction_smoothing_velocity">0.02</param>
          <param name="friction_max_fraction">0.1</param>
        </xacro:if>
        <xacro:unless value="${use_hardware}">
          <plugin>mock_components/GenericSystem</plugin>
          <param name="mock_interfaces">true</param>
        </xacro:unless>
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
      </transmission>

      <!-- additional joints follow the same pattern, one per moteus controller -->
    </ros2_control>
  </xacro:macro>
</robot>
```

The kinematic URDF joint with the same name must also declare a positive effort limit, e.g. `<limit lower="-3.0" upper="3.0" effort="2.0" velocity="1.0"/>`; `on_init()` fails without it. Its optional `<dynamics damping="..." friction="..."/>` enables the [friction compensation](#friction-compensation) for that joint.

Pairing `<xacro:if value="${use_hardware}">` with a `mock_components/GenericSystem` fallback (as shown above) lets you develop/test against simulated joints without real hardware attached, and switch to real hardware with a single xacro argument.

Controller-manager YAML (trimmed and generalized from a real working configuration):

```yaml
controller_manager:
  ros__parameters:
    update_rate: 500
    lock_memory: true
    thread_priority: 99

    hardware_components_initial_state:
      inactive:
        - moteus_hardware_system

    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster

    # ... your motion/trajectory controller(s) here ...

moteus_hardware_system:
  ros__parameters:
    execution_mode: "pipelined"       # "pipelined" or "strict_sequential"
    timeout_transport_us: 1000
    time_transport: false
    hw_diagnostics: false

    transport:
      usb_device: "/dev/fdcanusb"

joint_state_broadcaster:
  ros__parameters:
    publish_rate: 50
```

Launch the usual way, e.g.:

```bash
ros2 launch controller_manager ros2_control_node --ros-args \
  --params-file /path/to/controllers.yaml

# or, from a launch file that starts ros2_control_node with your robot_description
# and controller config, then spawns controllers:
ros2 run controller_manager spawner joint_state_broadcaster
ros2 run controller_manager spawner your_controller
```

The hardware component name in your controller YAML (`moteus_hardware_system` above) must match the `name` given to the `<ros2_control>` tag in your URDF/xacro.

## Configuration Reference

### Per-joint URDF/xacro `<param>`s

| Name | Type | Default | Required | Meaning |
|---|---|---|:---:|---|
| `encoder_offset` | double (radians) | — | **Yes** | Field-calibration trim, in joint space: if the measured joint angle is off by some amount, enter the correction here rather than re-homing hardware directly. Applied when re-zeroing the controller(s)' internal absolute position from the secondary encoder register(s) at `on_configure()`. See [Non-standard secondary-encoder homing](#non-standard-secondary-encoder-homing). |

Read in `on_init()`; the hardware component fails to initialize (`CallbackReturn::ERROR`) if this is missing on any joint.

### Per-joint URDF joint limits

| Name | Type | Default | Required | Meaning |
|---|---|---|:---:|---|
| `<limit effort="...">` | double (Nm) | — | **Yes** | Must be `> 0`. `torque_ff` commands are clamped to `[-effort, effort]` by the interface itself, because the controller_manager's joint limiter only handles the standard interfaces and doesn't know about `torque_ff`. The `effort` interface (torque group) is not clamped here. Also scales the friction compensation clamp (`friction_max_fraction`). |
| `<dynamics friction="...">` | double (Nm) | `0` | No | Coulomb friction of the joint, as measured by moving this joint alone. Must be `>= 0`. |
| `<dynamics damping="...">` | double (Nm·s/rad) | `0` | No | Viscous friction of the joint, as measured by moving this joint alone. Must be `>= 0`. |

Taken from the kinematic URDF `<joint>`, not from the `<ros2_control>` block: the limits as parsed by `hardware_interface` into `info_.limits`, `<dynamics>` parsed with urdfdom from the full URDF. Read in `on_init()`; the hardware component fails to initialize if any joint has no positive effort limit or a negative friction value.

### Per-actuator URDF/xacro `<transmission>` `<param>`s

| Name | Type | Default | Required | Meaning |
|---|---|---|:---:|---|
| `<actuator_name>.can_id` | int | — | **Yes** | The moteus controller's CAN arbitration ID for this actuator. Used to route outgoing command frames and to match incoming reply frames back to the actuator by their CAN source address. |

Read in `on_init()` from each `<transmission>`'s parameters, one per `<actuator>` it declares; the hardware component fails to initialize if any actuator is missing its `can_id`.

### Per-`differential`-transmission URDF/xacro `<param>`s

| Name | Type | Default | Required | Meaning |
|---|---|---|:---:|---|
| `joint1_encoder_actuator` | string | — | **Yes** (differential only) | Names which of this transmission's two `<actuator>`s the first joint's dedicated absolute secondary encoder is physically wired through. |
| `joint2_encoder_actuator` | string | — | **Yes** (differential only) | Names which of this transmission's two `<actuator>`s the second joint's dedicated absolute secondary encoder is physically wired through. Must name the transmission's *other* actuator from `joint1_encoder_actuator`. |

Only relevant for a `differential` transmission, where either joint's dedicated encoder could physically be wired to either actuator's board and the mapping can't be derived structurally. An `identity` transmission has exactly one joint and one actuator, so there's nothing to disambiguate and no param is needed. Read in `on_init()` from the `<transmission>`'s own parameters (not from either `<joint>`); the hardware component fails to initialize if either is missing on a `differential` transmission, or if together they don't name that transmission's two actuators one each.

### Hardware URDF/xacro `<param>`s (`<hardware>` block)

| Name | Type | Default | Required | Meaning |
|---|---|---|:---:|---|
| `friction_smoothing_velocity` | double (rad/s) | — | Only if a joint has friction | `v_s` of the friction compensation's `tanh(v / v_s)`, smooths the Coulomb sign change around zero velocity. Must be `> 0`. One value for all actuators. |
| `friction_max_fraction` | double | — | Only if a joint has friction | Clamp of the friction compensation as a fraction of the effort limit, in `[0, 1]`; `0` turns the compensation off. Converted to actuator space like a torque (see [Friction compensation](#friction-compensation)). |

Read in `on_init()`. Both are only required once a joint declares a non-zero `<dynamics>`; if present, they are validated either way.

### Node ROS parameters (declared in `on_init()` / `on_configure()`)

| Name | Type | Default | Required | Meaning |
|---|---|---|:---:|---|
| `hw_diagnostics` | bool | `false` | No | Read in `on_init()`, because state interfaces are exported before `on_configure()`. Adds the [diagnostic state interfaces](#actuator-state-interfaces-and-diagnostics-hw_diagnostics) per actuator and extends the cyclic query by the registers they need. Changing it requires reloading the hardware component. |
| `execution_mode` | string | `"auto"` | No | `"auto"` or `"strict_sequential"` selects blocking write-then-read-per-cycle behavior. `"pipelined"` selects fire-and-forget writes with replies collected on the following cycle. Any other value fails configuration. |
| `time_transport` | bool | `false` | No | Enables `TransportTiming` instrumentation on `on_activate()`; a CSV timing log is written on `on_deactivate()`. |
| `timeout_transport_us` | uint32 | `0` | Conditionally | Read/cycle timeout budget in microseconds. **Must be explicitly set to a non-zero value when `execution_mode` is `strict_sequential`** (configuration fails otherwise). In `pipelined` mode it may be left at `0`, but the code logs a warning that this can be problematic depending on the transport. |

### Transport parameters (declared by `TransportUSB` in `on_configure()`)

| Name | Type | Default | Required | Meaning |
|---|---|---|:---:|---|
| `transport.usb_device` | string | `"/dev/fdcanusb"` | No | Path to the serial device backing the fdcanusb-protocol USB-CAN adapter. |

### Actuator state interfaces and diagnostics (`hw_diagnostics`)

Every **actuator** (not joint) exports state interfaces prefixed with the actuator name from the `<transmission>` (e.g. `axis2_motor/rotor_position`). `rotor_position` and `torque_ff` always, the position loop terms only with `hw_diagnostics: true`:

| Interface | Unit | Source | Exported | Meaning |
|---|---|---|---|---|
| `rotor_position` | rad | `kEncoder0Position` | always | Rotor angle within one rotor revolution (primary encoder) |
| `torque_ff` | Nm | computed | always | Feedforward torque sent to the drive: controller torque + friction + ripple compensation, 0 in `IDLE` |
| `pid_p` | Nm | `kPositionKp` | `hw_diagnostics` | Proportional term of the drive's position loop |
| `pid_i` | Nm | `kPositionKi` | `hw_diagnostics` | Integral term |
| `pid_d` | Nm | `kPositionKd` | `hw_diagnostics` | Derivative term |

The registers are read as `int16` extra registers on every cycle's query (in ascending register order, which the moteus library requires) and are `NaN` if a register is missing from a reply. `torque_ff` is not read from the drive: it is the value `write()` computed, at full precision. A broadcaster runs between `read()` and `write()`, so it publishes the `torque_ff` of the previous cycle, the one in effect while the state of that cycle was measured. They are not part of the URDF, so `JointState` ignores them; they only show up in `dynamic_joint_states` of a broadcaster without an interface filter. The diagnostic registers make every reply frame larger, so leave `hw_diagnostics` off in normal operation.

> Only `can_id`, `encoder_offset`, the URDF joint effort limit, (for `differential` transmissions) `joint1_encoder_actuator`/`joint2_encoder_actuator`, and (once a joint has friction) `friction_smoothing_velocity`/`friction_max_fraction` are verified as strictly required — everything else has a code-level default. All defaults above are taken directly from `MoteusInterface::on_init()` (`hw_diagnostics`), `MoteusInterface::read_ros_parameters()` and `TransportUSB::declare_and_read_parameters()`.

## Behavior / How It Works

### Configuration and homing sequence

On `on_configure()`, the interface:

1. Reads the ROS parameters above and instantiates `TransportUSB`, then calls its `declare_and_read_parameters()` and `initialize()` (which opens and configures the serial device: raw/non-canonical mode, low-latency ASYNC flag, no flow control).
2. Builds fixed wire formats: commands are sent as `position`/`velocity`/`feedforward_torque` floats (everything else on the command side — kp/kd scale, torque/velocity/accel limits, voltage/current overrides, position bounds — is left at the controller's own defaults and not overridden per cycle; the velocity/accel defaults must be `nan`, see [Required drive configuration](#required-drive-configuration)). Query replies are read back as `int16` position/velocity/torque plus an `int8` fault code; everything else is ignored, except one extra register added specifically for the startup homing step: `kEncoder1Position` (secondary/output encoder), read as a float.
3. Sends an initial `MakeStop()` to every joint (with the extra encoder register attached) to get a first telemetry snapshot, then runs the watchdog in **strict** mode — any joint that doesn't answer aborts configuration. The startup frames go out **one at a time**, each in its own blocking `cycle()` (10 ms timeout): with all frames batched, the first cycle after opening the port regularly lost replies (suspected fdcanusb overload).
4. For each actuator, reads back its raw `kEncoder1Position` extra register value and stages it; once every actuator has a value staged, each transmission's `home()` picks out the raw reading(s) belonging to its own joint(s), offset-corrects them (`remainder(encoder_value - encoder_offset/2π, 1.0)`) and combines them into actuator-space command(s), and `MakeOutputExact` is issued per actuator to directly overwrite that moteus controller's internal absolute output position — this is the non-standard homing step described in detail below.
5. Cycles those `OutputExact` commands (again one frame at a time, 10 ms timeout each), re-checks the watchdog in strict mode.
6. Sends a final, batched `MakeStop()` to every joint before returning success, so the hardware is guaranteed to be in a safe, stopped state before the first `read()`/`write()` call from the controller manager. In `pipelined` mode this is a fire-and-forget write followed by a 5 ms sleep (to make sure a reply is buffered before the first `read()`); in `strict_sequential` mode it's a blocking 5 ms-timeout cycle.

If anything in this sequence throws or fails, `on_configure()` returns `CallbackReturn::ERROR` and the hardware component does not become usable.

### Command interface groups and mode switching

The five command interfaces of a joint are split into two groups. Which group a joint's claimed interfaces belong to decides its control mode (`CommandMode`, see `CommandMode.hpp`):

| Group | Interfaces | Mode | Sent to moteus |
|---|---|---|---|
| position/velocity | any of `position`, `velocity`, `torque_ff` | `PVC` | `PositionMode::Command` with position, velocity and feedforward torque; the controller's own PD gains stay active |
| torque | `effort`, optionally `friction_velocity` | `TC` | `PositionMode::Command` with position/velocity ignored and `kp_scale`/`kd_scale`/`ilimit_scale` forced to `0`, so only the feedforward torque drives the motor |
| — | nothing claimed | `IDLE` | `PositionMode::Command` with `NaN` position, `0` velocity, `0` torque, i.e. hold the drive's current internal set point (resynced to the measured position on entry, see below) |

The groups are mutually exclusive per joint: a controller can claim any subset of one group (e.g. only `position`, or `position` + `torque_ff` for gravity-compensated position control), but a joint never has interfaces from both groups claimed at the same time. This is what makes torque-only control safe to rely on. ros2_control only prevents two controllers from claiming the *same* interface; without the groups, a second controller could claim `position` on a joint while a torque controller holds `effort`, and the drive would suddenly switch from zero-gain torque control to stiff position control under the torque controller's feet. With the groups, once a controller has claimed `effort` on a joint, any claim on that joint's `position`/`velocity`/`torque_ff` is rejected, so the torque controller is guaranteed that the drive stays in torque-only mode for as long as it holds the claim. That's also why the feedforward torque of the position/velocity group is a separate `torque_ff` interface instead of reusing `effort`.

`friction_velocity` never commands motion: it only tells the [friction compensation](#friction-compensation) which velocity a torque controller intends. It is therefore only valid together with `effort`; claimed alone it would put the joint into `TC` with no torque at all, and is rejected.

Switching goes through the two ros2_control hooks:

1. **`prepare_command_mode_switch()`** (validation only). For every joint touched by the request, it snapshots the currently claimed interfaces, applies the requested start/stop interfaces to them, and asks the joint's transmission `validate_mode_switch()`:
   - `identity`: the joint's resulting claims must not mix groups, and `friction_velocity` needs `effort`.
   - `differential`: both joints must not mix groups **and** must claim the exact same set of interfaces, since each actuator's command is a combination of both joints and the two actuators can't run in different modes.

   The snapshots are always restored afterwards, whether the check passed or not. If any transmission says no, the whole switch is rejected (`return_type::ERROR`) and every joint of that transmission is logged with its requested interface set and the reason (mixed groups, or differing claims within the transmission). Interfaces belonging to other hardware components are ignored.
2. **`perform_command_mode_switch()`** (commit). Applies the start/stop interfaces for real, resets the command value of every newly claimed interface to a safe default (`NaN` position, `0` velocity/`torque_ff`/`effort`/`friction_velocity`) so a stale value from a previous controller is never sent, derives each joint's `CommandMode` from its claims, and then lets every transmission copy the joint modes onto its actuators (`perform_mode_switch()`). The modes are applied per actuator from then on. `perform_mode_switch()` returns whether any of its actuators changed mode; all actuators of such a transmission are flagged for a setpoint resync.

#### Setpoint resync after a mode change

All three modes are sent as moteus position mode; `TC` only sets `kp_scale`/`kd_scale` to `0`. The drive therefore never sees a mode change, and its internal position set point is never cleared: a `NaN` position means "keep the current set point", which is only captured from the measured position while the set point is still empty (after `MakeStop()`). Through a whole torque-controller session the set point stays at the pose where the drive last held position. Once `kp_scale` is back to `1` in `IDLE` or `PVC`, the position loop pulls towards that old pose with the full error.

To prevent this, the first `PVC` or `IDLE` frame after an actuator's mode changed sends the actuator's last measured position instead of the commanded or `NaN` position, which overwrites the set point. Afterwards the normal commands continue from there. If no reply to that frame arrives in the next `read()`, the resync is sent again with a fresh measurement, since only a reply proves the drive received it. The `TC` branch ignores the flag, so a switch into `TC` keeps it pending until the next `PVC`/`IDLE` frame.

moteus only takes over a commanded position directly when neither a velocity nor an acceleration limit is active. With a limit set (including the drive defaults), the position becomes a trajectory target that starts at the stale set point, and the spike happens anyway. That's why both default limits must be `nan` ([Required drive configuration](#required-drive-configuration)).

Example: with the differential wrist joints `axis5`/`axis6`, a controller claiming `axis5/position` and `axis6/position` is accepted; one claiming only `axis5/position`, or `axis5/position` + `axis6/effort`, is rejected. On an `identity` joint, claiming `axis1/position` + `axis1/effort` is rejected, `axis1/position` + `axis1/torque_ff` is fine. `axis1/effort` + `axis1/friction_velocity` is fine, `axis1/friction_velocity` alone is rejected.

### The read/write cycle

Every cycle, `make_cyclic_commands()`:

- Rotates a per-cycle `send_order_` array by one position, so the order in which actuators' frames are placed in the outgoing buffer shifts every cycle rather than always sending the same actuator first — this exists specifically to spread out reply-timeout risk evenly across actuators; see [Reply-latency jitter and the effective frequency ceiling](#reply-latency-jitter-and-the-effective-frequency-ceiling).
- Maps the claimed command interfaces to joint-space physical commands depending on the joint's mode (`joint_interface_to_joint_physical()`):
  - **`PVC`**: `position`, `velocity` and `torque_ff` are passed through; any of them that isn't claimed falls back to its neutral value (`NaN` position, `0` velocity, `0` torque). `torque_ff` is clamped to the URDF effort limit.
  - **`TC`**: position `NaN`, velocity taken from `friction_velocity` (`0` if not claimed or `NaN`), torque taken from `effort`. The velocity is not sent in `TC`, it only feeds the friction compensation.
  - **`IDLE`**: position `NaN`, velocity `0`, torque `0`.
- Runs each transmission's `joint_to_actuator()` to get actuator-space commands. The transmissions only convert these physical values; which interface filled them and what is sent is decided by the mode.
- Builds one frame per actuator according to that actuator's mode (see the table above). An actuator flagged for a [setpoint resync](#setpoint-resync-after-a-mode-change) gets its measured position instead of the commanded one in its next `PVC`/`IDLE` frame. `NaN` velocity/torque values are replaced by `0`, the [friction compensation](#friction-compensation) for the actuator's commanded velocity is added to the torque in `PVC` and `TC`, and position and velocity are converted from radians / rad·s⁻¹ to the motor revolutions / rev·s⁻¹ units moteus expects (`value / 2π`).

**strict_sequential**: `write()` builds commands and performs a single blocking `transport_->cycle()` (write, then block for replies up to `timeout_transport_us`); `read()` then just parses whatever `cycle()` already collected.

**pipelined**: command building and the transport write happen inside `read()` (fire-and-forget `transport_->write()`, immediately followed on the *next* `read()` call by `transport_->read()` collecting the replies from the previous cycle's write, bounded by a fixed 200 µs internal timeout, `pipelined_read_timeout_us`). `write()` in this mode is a no-op.

That 200 µs figure isn't a real wait budget in the sense of "how long a reply is allowed to take" — replies should already be sitting in the OS's read buffer by the time this `read()` runs, since they were sent in response to the *previous* cycle's write. It exists to let the cycle slightly overshoot: at typical update rates there's usually some slack left in a cycle's period, and that slack can absorb an occasionally-late reply (see [Reply-latency jitter and the effective frequency ceiling](#reply-latency-jitter-and-the-effective-frequency-ceiling)) and let the loop catch back up on the next iteration, rather than dropping the reply outright the instant the nominal period elapses. It's an empirically chosen constant based on commonly observed cycle timings, not a value derived from any particular update rate or hardware configuration — it may need tuning for setups with different timing characteristics.

While the hardware component is loaded but not yet **active**, `read()` still runs every cycle and repeatedly sends `MakeStop()` to every joint (instead of live commands), so an inactive-but-configured interface keeps the hardware safely stopped.

### Execution modes: strict_sequential vs. pipelined

| Mode | Write | Read | Timeout behavior |
|---|---|---|---|
| `strict_sequential` (default / `"auto"`) | Blocking write, waits for all replies before returning | Reads whatever the preceding blocking cycle already collected | `timeout_transport_us` **must** be set explicitly (>0); the full write+read cycle is bounded by it |
| `pipelined` | Fire-and-forget; does not wait for replies | Reads back the previous cycle's replies, bounded by a fixed ~200 µs overshoot allowance | `timeout_transport_us` may be `0`, with a logged warning that this can be problematic depending on the transport |

`strict_sequential` is simpler and deterministic per-cycle but pays the full round-trip latency inline every cycle. `pipelined` overlaps the round-trip with other work at the cost of state (commands and telemetry are always one cycle removed from each other) and requires care around startup ordering (hence the extra flush/sleep at the end of `on_configure()`).

### Reply-latency jitter and the effective frequency ceiling

The moteus controller runs on a single-core MCU that has to service its own control-loop interrupt (running at its configured PWM/control frequency) alongside CAN-FD frame handling. CAN traffic only gets processed with whatever CPU headroom is left over from that interrupt load, so reply latency isn't constant: a controller that normally replies in roughly 200–300 µs will occasionally take 600–800 µs if it happens to be busy servicing its own control loop right when a command arrives. This is a property of the moteus controller itself, not of this package's transport.

On a multi-joint bus, whichever joint's command is sent **last** in a given cycle has the least slack left before the shared read timeout — it's the one most likely to occasionally miss the reply window and register as a dropped reply that cycle. The `send_order_` rotation described above exists specifically to counter this: instead of always disadvantaging the same joint, the "sent last, least slack" position moves around the joint list every cycle, distributing this random tail latency evenly across all joints rather than concentrating it on one.

This is also why the software watchdog below tolerates a short run of misses rather than failing on the very first one: an isolated single-cycle miss caused by this kind of scheduling jitter on the controller side is expected and not itself a sign of a real communication problem — only a sustained or repeated pattern of it is.

**Practical implication:** today, the effective frequency ceiling for a given setup is generally set by the moteus controllers' own reply-latency jitter under their control-loop interrupt load, not by this package's transport layer. Pushing `update_rate` and/or tightening `timeout_transport_us` too close to a controller's typical reply time makes these jitter-driven dropouts increasingly frequent. One way to claw back CPU headroom on the controller side is to lower the moteus PWM frequency (which is also its control-loop frequency) — fewer interrupts per second leaves more CPU time free to service CAN traffic promptly, at the cost of that controller's own control-loop bandwidth.

### Friction compensation

The interface adds a friction compensation torque per actuator to the torque it sends, so the controllers above only deal with the rigid body dynamics:

```
tau_friction = clamp(coulomb · tanh(v / v_s) + viscous · v, ±max)
```

**Where the values come from.** Friction is declared per joint with the standard URDF `<dynamics friction="..." damping="..."/>`, as identified by moving each joint alone. `on_init()` turns it into a `Friction` per joint (`v_s = friction_smoothing_velocity`, `max = friction_max_fraction · effort limit`), and each transmission converts it to its actuators once (`joint_to_actuator_friction()`):

| Transmission | coulomb, viscous | max |
|---|---|---|
| `identity` | copied | copied |
| `differential` | `(joint1 + joint2) / 4` on both actuators | `(joint1 + joint2) / 2` |

The differential split assumes two equal motors: moving one joint alone turns both actuators, and the joint feels the sum of both (`tau_joint1 = tau_a + tau_b`), so each actuator carries half of a joint's friction; the two joints give two estimates of that half, which are averaged. The clamp is a torque limit and maps like the effort command, `tau_a = (tau_1 + tau_2) / 2`. Compensating per actuator keeps combined wrist moves right: when both joints move, the actuator friction lands on the joints in the proportion the differential dictates, which two independent joint models can't represent. The effective values are logged per actuator at startup.

**Which velocity.** Friction compensation needs the velocity the controller intends, not the measured one (which would make the Coulomb sign chatter at standstill):

- **`PVC`**: the claimed `velocity` command. Without a claimed `velocity` (e.g. `position` only) there is no compensation.
- **`TC`**: the claimed `friction_velocity`, e.g. a reference velocity of an impedance controller; `0` (no compensation) if it isn't claimed. A torque controller that wants no compensation, such as gravity compensation, writes `0`.
- **`IDLE`**: none.

The velocity runs through the same joint-to-actuator conversion as the commands, so for the differential `v_a = v_1 + v_2`, `v_b = v_1 - v_2`.

**Limits and interactions:**

- The clamp is applied after the joint-space `torque_ff` clamp, so the total torque can exceed the URDF effort limit by up to `friction_max_fraction`. Keep `servo.max_current_A` above that sum.
- The compensation is added after everything a controller does: a controller's own torque scaling, rate limits and start ramps don't apply to it. A controller that ramps in from the measured torque starts from a torque that already contains the previous compensation: if its reference keeps moving during the ramp, the friction is counted twice, fading out until the ramp ends. With a holding reference (the default after activation) nothing is doubled, only the previous compensation fades out with the ramp.
- A blocked joint with a moving reference gets up to `coulomb` pushed in the reference direction.
- The actuator `torque_ff` state interface shows the feedforward torque sent to the drive, friction included.
- The MuJoCo hardware (`robotarm_mujoco_hardware`) accepts `friction_velocity` with the same claim rules but has no compensation.

### Watchdog and fault handling

This package implements two independent layers of fault detection at the ros2_control level (the moteus controllers also run their own firmware-side command watchdog, left at its default configuration and not touched by this plugin):

1. **Immediate hardware fault check** (`read()`): if an actuator's parsed `Query::Result.fault` code is a real fault (non-zero and below 96), `read()` immediately logs `RCLCPP_FATAL` and returns `hardware_interface::return_type::ERROR` for that cycle — no filtering or grace period. Codes `>= 96` (`kFirstLimitCode`) are not faults: the drive keeps running and only reports which limit is currently active (e.g. `99` = `servo.max_current_A`). They are logged as a throttled warning and clear themselves once the limit is no longer hit.
2. **Software communication watchdog** (`MoteusInterface::watchdog()` / `Actuator::update_status()`), run once per `read()` call for every actuator:
   - Each actuator tracks `consecutive_failures_` (reset to 0 on any successful reply, incremented on any missed reply) and an exponentially-weighted `failure_rate_` (`α = 0.01`, i.e. roughly a 100-cycle time constant), where each missed reply counts as `1.0` and each success as `0.0` in the filter.
   - An actuator is considered to be **in an error state** if `consecutive_failures_ >= 3` **or** the filtered `failure_rate_ > 0.10` (10%).
   - In *strict* mode (used only during `on_configure()`), a single missed reply from any actuator is fatal and aborts configuration.
   - In normal (non-strict) operation, a single missed reply is only logged as a warning, but the error-state thresholds above still apply — occasional missed replies are tolerated, sustained or bursty communication loss is not, and either condition returns `hardware_interface::return_type::ERROR` from `read()`.

What happens to the drives depends on how control ends:

- **`ERROR` from `read()`/`write()`** → ros2_control calls `on_error()`, which sends `MakeBrake()` to every actuator instead of a stop. A stopped drive lets the arm fall; brake mode shorts the phases and damps it. Brake mode never runs into the drive's command watchdog, so the drives keep braking after this last frame until the next `on_configure()` stops them. A drive that is in fault ignores it (only a stop leaves a fault), and an unreachable one ends in its `servo.timeout_mode`. `on_error()` returns `SUCCESS` even if the write fails, so the component ends up `UNCONFIGURED` rather than finalized, and it clears `is_active_`, so a following `on_shutdown()` does not override the brake with a stop.
- **`on_deactivate()`** (and `on_shutdown()`, which calls it while still active) sends a final `MakeStop()` to every joint before giving up control.

### Non-standard secondary-encoder homing

> **This is a project-specific workaround, not a general recommendation.** If your setup uses a standard moteus homing flow (index search, absolute encoder wired as the primary commutation encoder, `d rezero`, etc.), you can remove this step entirely and go straight from the initial `MakeStop()` telemetry cycle to normal operation.

Because of restrictions in the author's hardware/mounting setup, this interface does not rely on the moteus controller's own built-in homing procedure. Each joint has its own dedicated absolute secondary encoder, wired into one of its actuator's moteus boards — not into the motor's own commutation encoder — so correcting a joint's measured position is a matter of entering a plain joint-space trim (`encoder_offset`), not reasoning about individual motors. Which actuator's board a given joint's encoder is wired through only matters for a `differential` transmission (see `joint1_encoder_actuator`/`joint2_encoder_actuator` in [Configuration Reference](#configuration-reference)) — a 1:1 (`identity`) joint has only one actuator to begin with, so there's nothing to name. Instead, during every `on_configure()` call, it:

1. Queries an **extra register**, `kEncoder1Position` — moteus's secondary/output encoder position — by adding it to the `Query::Format` as an extra float field on the initial `MakeStop()` telemetry request, for every actuator.
2. For every actuator, reads the raw value back out of its own reply `extra[]` array (failing configuration outright if the register isn't present in the reply, which would indicate a query-format mismatch) and stages it. No offset correction or joint-space math happens yet — this step is purely per-actuator.
3. Each transmission's `home()` then picks out, from the actuators it owns, whichever raw reading(s) belong to its own joint(s) — trivial for a 1:1 (`identity`) joint (its one actuator), or resolved via `joint1_encoder_actuator`/`joint2_encoder_actuator` for a differential pair — offset-corrects each with `remainder(encoder1_value - encoder_offset / (2π), 1.0)`, and combines them into the corresponding actuator-space value(s): a straight passthrough for `identity`, or the same sum/difference relationship `joint_to_actuator()` already uses for a differential pair.
4. Sends each resulting actuator-space value via `MakeOutputExact`, which tells that moteus controller to directly overwrite its internal absolute output position estimate with this value, rather than deriving it from an index search or the primary encoder's own calibrated absolute reading.

This happens on *every* `on_configure()` — not just once at first power-up — so every joint's secondary encoder must be an absolute (not incremental) sensor for this to make sense: the interface re-derives absolute position from it every time the hardware component configures, rather than trusting the moteus controller(s) to retain or recompute it independently.

If you don't need this — e.g. you have a standard absolute commutation encoder setup that moteus can home on its own — this whole step (and the `kEncoder1Position` extra-register plumbing around it) can simply be deleted from `on_configure()`, leaving the ordinary post-`MakeStop()` configuration flow.

## Custom Transport Layer (Experimental)

> **Experimental.** `TransportUSB` is a complete, from-scratch rewrite of the transport layer — it does not share code, architecture, or ongoing maintenance with the upstream moteus C++ transport. Do not expect a line-level diff between the two to reveal much; that's expected. It is also written specifically and only for the **official mjbots fdcanusb adapter** — it is not a general-purpose fdcanusb-protocol implementation, and other CAN-FD adapters, clones, or UART-mode devices are neither supported nor tested.

### Why rewrite it

The stock `mjbots/moteus` C++ transport (`lib/cpp/mjbots/moteus/moteus_transport.h`) is designed around a **background event-loop thread**: every `Transport` implementation (`Fdcanusb`, `Socketcan`) owns a `ThreadedEventLoop` that runs on its own `std::thread`, and `Cycle()`/`BlockingCycle()` post work onto that thread and block a caller-side condition variable waiting for a callback. Timing is governed by a set of independent wait budgets (`min_ok_wait_ns`, `min_rcv_wait_ns`, `rx_extra_wait_ns`, `final_wait_ns`) that accumulate and extend dynamically as data trickles in.

That model is well suited to general-purpose, potentially multi-transport, asynchronous use (the reference `tview`/`moteus_tool` tooling, arbitrary numbers of devices, mixed transports) but is a poor fit for a single ros2_control cycle running on its own real-time-managed thread: an extra background thread, a mutex/condition-variable handoff, and dynamically-extending wait windows all add scheduling and latency variance that a periodic RT-managed control loop would rather avoid.

`TransportUSB` in this package instead:

- Runs entirely **synchronously on the calling thread** — no background thread, no condition variables, no `Post()`/callback machinery. `write()`, `read()`, and `cycle()` are plain blocking calls invoked directly from `read()`/`write()` in the hardware interface, which is itself already being driven by ros2_control's own real-time-aware update loop.
- Uses a **single, caller-supplied timeout budget** per `read()`/`cycle()` call (`timeout_us`) rather than the stock transport's multiple independently-extending wait windows — the caller (the hardware interface) decides up front how much time a cycle is allowed to take, which maps naturally onto a fixed-rate control loop's period budget.
- Uses **fixed-size, pre-allocated `char` buffers** (4 KB TX/RX) and byte-level hex encode/decode helpers (a precomputed hex lookup table) instead of `snprintf`-based formatting, avoiding per-frame heap allocation and `printf`-family overhead on the hot path.
- Sets `ASYNC_LOW_LATENCY` on the serial port and switches it into raw/non-canonical mode explicitly, and opens it non-blocking, polling with `ppoll()` against a single deadline rather than the layered-timeout retry model above.
- Adds first-class **timing instrumentation** (`TransportTiming`) as a plain, always-present member — a zero-cost-when-disabled set of `clock_gettime(CLOCK_MONOTONIC_RAW)` markers around encode / write-syscall / round-trip / drain phases of each cycle, dumpable to CSV — which the stock transport has no equivalent of.

### What carried over / what's different

| Aspect | Stock `mjbots::moteus` transport | This package's `TransportUSB` |
|---|---|---|
| Threading | Dedicated background `ThreadedEventLoop` thread per transport, callback-based completion | Fully synchronous, runs on the caller's thread |
| Timing model | Multiple independently-extending wait windows (`min_ok_wait_ns`, `rx_extra_wait_ns`, `final_wait_ns`, …) | One fixed timeout per `read()`/`cycle()` call, deadline computed once up front |
| Retry / UART support | Built-in per-frame retry logic, CRC-8 checksums, UART auto-detect vs. fdcanusb | None — no retries, no checksums, no UART fallback; a single always-fdcanusb-protocol code path |
| Async API | `Cycle()` (async, callback) + `BlockingCycle()` (blocking wrapper) | Only a blocking API: `write()`, `read()`, `cycle()` |
| Transport selection | `TransportFactory`/`TransportRegistry` auto-detects fdcanusb vs. SocketCAN vs. UART at runtime | Single hardcoded transport (`TransportUSB`) instantiated directly by `MoteusInterface`; a `Transport` base class exists for future alternatives but none ship today |
| Line/frame parsing | `Tokenizer`-based line parsing, checksum validation, `OK`/`ERR` handling for UART retry logic | Minimal `rcv <id> <data> [flags]` line parser only; no `OK`/`ERR` handling, no checksums |
| Wire protocol on the bus | fdcanusb ASCII protocol (`can send <id> <hexdata> [B/b] [F/f]` / `rcv <id> <hexdata> [flags]`) | Same fdcanusb ASCII protocol, targeting only the official mjbots fdcanusb device — this part is intentionally compatible |
| Instrumentation | None built in | `TransportTiming`: per-stage microsecond timing, optional, dumpable to CSV |

The one thing that is **not** different is the wire format: `TransportUSB` speaks the same fdcanusb line protocol as the stock transport (`can send <hex-id> <hex-payload> [B|b] [F|f]` out, `rcv <hex-id> <hex-payload> [flags]` in), including the same DLC round-up padding scheme (`0x50` padding bytes) — so it talks to the same official fdcanusb hardware, just without going through mjbots's own client-side transport code to do it.

### Divergence from upstream

`TransportUSB` was originally forked from, and inspired by, the moteus firmware/transport code around the **v1.0** era (the vendored client library in this package's `CMakeLists.txt` is pinned to commit `d38a25326b47077e0e5645492e9b7cb1b84d5f8e`, tagged `cpp/v1.0.0`). Since then it has diverged completely and is maintained **independently** — it does **not** track upstream moteus transport changes, bug fixes, or protocol extensions going forward.

Implications:

- If a future moteus firmware or fdcanusb protocol revision changes the ASCII line format, checksum requirements, or adds new flags, this transport will need to be updated by hand — it will not pick up such changes by bumping the vendored moteus dependency.
- Only the register/command-construction side of the vendored moteus library is used here (`Controller::Make*`, `Query::Parse`, register/format definitions) — never its `Transport`/`Fdcanusb`/`Socketcan` classes. Bumping the `FetchContent` pin to a newer moteus release only affects the register protocol layer, not this transport.
- Only the official mjbots fdcanusb adapter is supported today; there is no SocketCAN (native Linux CAN interface) implementation in this package, unlike the stock library, and no support for other USB-CAN adapters or clones.

## Known Limitations / Roadmap

- `package.xml` still carries placeholder `TODO` text for `<description>` and `<license>`.
- Only the official mjbots fdcanusb adapter is supported; no SocketCAN transport, and no support for other USB-CAN adapters.
- The practical frequency ceiling today comes from the moteus controllers' own reply-latency jitter under their control-loop interrupt load (see [Reply-latency jitter and the effective frequency ceiling](#reply-latency-jitter-and-the-effective-frequency-ceiling)), not from this package's transport — running near that edge increases sporadic, watchdog-tolerated reply dropouts.
- The secondary-encoder homing step in `on_configure()` is a setup-specific workaround (see above), not a general moteus homing solution — anyone without the author's aux-encoder wiring should remove it.
- The required drive configuration (`servo.default_velocity_limit`/`default_accel_limit` = `nan`, see [Required drive configuration](#required-drive-configuration)) is not checked at startup; a drive with limits set only shows up as a torque spike after leaving torque mode.
- The custom transport has no retry logic and no checksum support — it assumes a clean link to the official fdcanusb device.
- The transport does not track upstream moteus protocol/firmware changes going forward (see [Divergence from upstream](#divergence-from-upstream)).

## Contributing

This package is shared in case it's useful to others in the mjbots/moteus and ros2_control communities — issues, questions, and pull requests are welcome. If you run into a problem, please include your moteus firmware version, the transport/execution-mode configuration you're using, and (if relevant) a `time_transport`-enabled timing CSV.

## License & Acknowledgments

**This package does not currently have a license file.** `package.xml` still declares a placeholder (`TODO: License declaration`) license, and no `LICENSE` file exists in this repository at the time of writing — until that's resolved, treat the code as all-rights-reserved by default.

This package depends on and is built against the [mjbots/moteus](https://github.com/mjbots/moteus) project's C++ client library, which is licensed under the [Apache License 2.0](https://github.com/mjbots/moteus/blob/main/LICENSE), © mjbots Robotic Systems, LLC. This package uses that library's register/command-construction and parsing code (`Controller`, `Query`, protocol/register definitions); the transport layer described above is an independent rewrite and is not derived from mjbots's transport implementation. moteus is a product of mjbots Robotic Systems, LLC — this package is an independent, unofficial integration and is not affiliated with or endorsed by mjbots.
