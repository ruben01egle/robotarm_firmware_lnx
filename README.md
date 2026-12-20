# robotarm_firmware_lnx

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS_2-Jazzy-22314E?logo=ros)](https://docs.ros.org/en/jazzy/)
[![License: MIT](https://img.shields.io/badge/license-MIT-22314E)](LICENSE)

Real-time firmware for a 6-axis robot arm on mjbots moteus drives, built on ROS 2 `ros2_control`. It runs on a
PREEMPT_RT PC at 500 Hz and talks to the drives over CAN-FD.

- moteus hardware interface with its own real-time transport, a differential wrist, friction compensation and
  online-learned torque ripple compensation
- Joint streaming, Cartesian jogging and MoveIt trajectories, all with inverse dynamics feedforward
- Gravity compensation and Cartesian impedance
- Operating modes: clients request a mode, the firmware switches controllers and hardware
- Full-rate recording and identification sweeps, also started from a remote GUI
- MuJoCo simulation with the same controllers

GUI, motion planning and mission logic live on a separate high-level PC (another repository). This PC needs none of
it: it boots on its own into a safe, limp state.

## Architecture

![System topology](docs/figures/system_topology.svg)

Every 2 ms the `controller_manager` reads the drives, updates the active controllers and writes the new setpoints.
The controllers form chains: an upstream controller turns an input (joint target, twist, trajectory) into a smooth
joint reference, a downstream controller turns that into drive commands. Only the `mode_manager` switches
controllers and hardware; clients request a mode such as `ARMED`, `JOINT_STREAM`, `CARTESIAN_JOG`, `TRAJECTORY`,
`GRAVITY_COMP` or `IMPEDANCE`.

![Controller chains](docs/figures/controller_chains.svg)

PVC: moteus position loop plus feedforward torque. TC: torque only.

## Packages

| Package | What it is |
|---|---|
| [`moteus_interface`](src/moteus_interface/README.md) | `ros2_control` hardware plugin for the moteus drives |
| [`robotarm_controllers`](src/robotarm_controllers/README.md) | the custom controllers in the chains above |
| `robotarm_bringup` | launch files, `controllers.yaml`, `ripple.yaml` and the `mode_manager` |
| [`robotarm_tools`](src/robotarm_tools/README.md) | recorder, sweep runner, `data_tools` node for the GUI |
| [`robotarm_mujoco`](src/robotarm_mujoco/README.md), [`robotarm_mujoco_hardware`](src/robotarm_mujoco_hardware/README.md) | MuJoCo simulation and its hardware plugin |
| `robotarm_description` (submodule) | URDF, meshes and the `robotarm_rbd` dynamics library |
| `robotarm_interface` (submodule) | messages, services and actions shared with the high-level PC |

## Getting started

Needs ROS 2 Jazzy, or the [devcontainer](.devcontainer/README.md), which has all dependencies.

```bash
git clone --recursive git@github.com:ruben01egle/robotarm_firmware_lnx.git
cd robotarm_firmware_lnx
colcon build --symlink-install    # symlink: the ripple learner writes ripple.yaml back into the source tree
source install/setup.bash
```

Start one of:

```bash
ros2 launch robotarm_bringup robotarm_mock.launch.py      # mock joints, no hardware
ros2 launch robotarm_mujoco sim.launch.py                 # MuJoCo simulation
ros2 launch robotarm_bringup robotarm_hardware.launch.py  # the real arm
```

The arm starts limp. Request a mode to move it:

```bash
ros2 service call /mode_manager/set_mode robotarm_interface/srv/SetMode "{target: {mode: 1}}"   # ARMED
ros2 topic echo /mode_manager/state
```

Before running the real arm, set up the host as in [docs/REALTIME_SETUP.md](docs/REALTIME_SETUP.md) and configure
the drives as in [docs/motor_cfg](docs/motor_cfg/README.md).

## Documentation

| Topic | Where |
|---|---|
| Modes, controller inputs, switching rules (for GUI and client authors) | [docs/controller_switching](docs/controller_switching/README.md) |
| Hardware interface: transport, homing, friction and ripple compensation, faults | [src/moteus_interface](src/moteus_interface/README.md) |
| Controllers and their math | [src/robotarm_controllers](src/robotarm_controllers/README.md), [docs/cartesian_impedance](docs/cartesian_impedance/README.md) |
| Torque ripple learner | [docs/LMS.md](docs/LMS.md) |
| Drive configuration | [docs/motor_cfg](docs/motor_cfg/README.md) |
| Real-time host setup | [docs/REALTIME_SETUP.md](docs/REALTIME_SETUP.md) |
| Recording and identification | [src/robotarm_tools](src/robotarm_tools/README.md), [docs/identification](docs/identification/README.md), [analysis](analysis/README.md) |
| Simulation | [src/robotarm_mujoco](src/robotarm_mujoco/README.md) |
| Inertia, tuning logs, transport timing | [docs/dynamics](docs/dynamics/README.md), [docs/tuning](docs/tuning/README.md), [docs/timing](docs/timing) |

## License

[MIT](LICENSE). `moteus_interface` builds against the [mjbots/moteus](https://github.com/mjbots/moteus) client
library (Apache-2.0), which is downloaded at build time and not part of this repository. This project is not
affiliated with mjbots.
