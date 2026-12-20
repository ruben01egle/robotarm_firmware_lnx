# moteus motor configuration

Setup and reference for the six moteus r4.11 drives of the arm, each with an AS5048B output encoder.

| Axis | Motor | Gearbox |
|---|---|---|
| 1 to 3 | Eaglepower LA8308 | GT3 belts: 1:6, 1:30 (two stages), 126:11 ≈ 1:11.45 (two stages) |
| 4 | Eaglepower LA8308 | 1:4 |
| 5/6 (wrist) | 2 × T-Motor MN5008 KV170 | 1:6 belt each, then a differential. The drives drive the differential inputs, not the joints |

The MN5008 replaced overheating BE4108 380KV motors: [wrist_motor_selection.md](wrist_motor_selection.md), [mn5008_testing.md](mn5008_testing.md), [x4108_testing.md](x4108_testing.md).

The `actuator<id>_moteus_r411_<motor>.cfg` files are full register dumps and the **source of truth for what is flashed**. They are named per CAN ID, because drives 5 and 6 each move both wrist joints. This page covers only the values set for this robot.

All values on this page are taken from the dumps (last taken 2026-10-30, axis 2 cogging scale set to 0 on 2026-12-18). If a drive is changed, re-dump it and update this page from the dump.

Verified on the arm on 2026-10-27: limits, directions, encoder signs, and switching from torque control back to position control.

## TODO

- [ ] Test `MakeBrake()` (what `MoteusInterface::on_error()` sends) on the arm: sag of axis 2/3 under gravity with payload, and the stop from full speed, compared to the drive watchdog (`timeout_mode` 12).
- [ ] Depending on that, maybe use brake as the drive watchdog behaviour (`servo.timeout_mode 15`), so a dead host ends in the same state as `on_error()`.

## Units

`motor_position.rotor_to_output_ratio` is set on every axis, so all positions, velocities, limits and gains are at the **output**, after the gearbox. `moteus_interface` only converts rev ↔ rad; direction and ratio live on the drive.

| Quantity | moteus unit | From URDF |
|---|---|---|
| `servopos.*` | rev | `rad / 2π` |
| `servo.max_velocity`, `max_velocity_derate` | rev/s | `(rad/s) / 2π` |
| `pid_position.kp` / `ki` / `kd` / `ilimit` | Nm/rev, Nm/(rev·s), Nm/(rev/s), Nm | |

The wrist "output" is the differential input after the 1:6 belt. `DifferentialTransmission` maps it (rev, 1:1 bevel gears assumed), with `a` = drive 5 (`wrist_a`), `b` = drive 6 (`wrist_b`):

```
a = j5 + j6        j5 = (a + b) / 2        τ_j5 = τ_a + τ_b
b = j5 − j6        j6 = (a − b) / 2        τ_j6 = τ_a − τ_b
```

## Setup procedure

Uses `moteus_tool` (`pip install moteus`) and the fdcanusb. In `--console`, `conf set <param> <value>`, persistent only after `conf write`.

1. **Firmware v1** or newer (v1 renamed `servo.pid_dq.max_desired_rate` to `servo.max_current_desired_rate`).
2. **CAN ID.** A fresh drive answers on 1. The new ID is active at once, reconnect before `conf write`:
   ```
   python3 -m moteus.moteus_tool --target 1 --console
   conf set id.id 2
   ```
   IDs must match `can_id` in `robotarm.ros2_control.xacro`: 1 to 4 for axis 1 to 4, 5 `wrist_a`, 6 `wrist_b`.
3. **Calibrate** with the motor free, no belt:
   ```
   python3 -m moteus.moteus_tool --target <id> --calibrate --cal-bw-hz 400     # axis 2: 200
   ```
   Writes `motor.*`, `servo.pid_dq_hz` and `motor_position.sources.0.pll_filter_hz`. Redo after a motor or drive swap, then recompute `max_current_A` (Kv changes).
4. **Output encoder** (aux2, I2C, see [encoders](#encoders)):
   ```
   conf set aux2.pins.0.mode 13
   conf set aux2.pins.1.mode 13
   conf set aux2.i2c.i2c_hz 400000
   conf set aux2.i2c.i2c_mode 1
   conf set aux2.i2c.pullup 0
   conf set aux2.i2c.devices.0.type 1
   conf set aux2.i2c.devices.0.address 64
   conf set aux2.i2c.devices.0.poll_rate_us 1000
   conf set motor_position.sources.1.aux_number 2
   conf set motor_position.sources.1.type 7
   conf set motor_position.sources.1.i2c_device 0
   conf set motor_position.sources.1.cpr 65536
   conf set motor_position.sources.1.reference 1
   conf set motor_position.sources.1.pll_filter_hz 10
   conf set motor_position.sources.1.offset <counts>
   ```
   Axis 1 uses I2C device slot 1 instead of 0. `sources.1.sign` is −1 on drive 6, 1 elsewhere.
5. **Gearbox and direction**: `motor_position.rotor_to_output_ratio`, `motor_position.output.sign`.
6. **Shared limits**: `servo.max_voltage`, flux braking, `pwm_rate_hz`, `max_current_desired_rate`, `max_velocity_derate`.
7. **Per axis limits and PID**, from the URDF ([formulas](#limits-from-the-urdf)). Disable the drive trajectory limits, `moteus_interface` requires it:
   ```
   conf set servo.default_velocity_limit nan
   conf set servo.default_accel_limit nan
   ```
8. **`conf write`**, then dump and commit:
   ```
   python3 -m moteus.moteus_tool --target <id> --dump-config > actuator<id>_moteus_r411_<motor>.cfg
   ```
   `<motor>` = `eaglepower_8308` or `mn5008`. `--restore-config <file>` puts a dump back; its calibration belongs to that motor/drive pair.

**Cogging table** (off on every axis since 2026-12-18): the host side ripple learner in `moteus_interface` ([docs/LMS.md](../LMS.md)) replaces it, and a drive side table would end up in what the learner fits. Axis 2 still has a table stored. To measure one anyway, with the first belt stage fitted and tensioned and the second off:
```
python3 utils/compensate_cogging.py --target 2 --split-count 16 -o cogging.json
python3 utils/compensate_cogging.py --target 2 -i cogging.json --store
```
`utils/` is in the moteus source fetched to `build/moteus_interface/_deps/moteus-src/`.

## Values

### Shared

| Parameter | Value | Meaning |
|---|---|---|
| `servo.max_voltage` | 35 V | Overvoltage fault |
| `servo.flux_brake_margin_voltage` / `_resistance_ohm` | 8 V / 0.06 Ω | Flux braking from 27 V, 16.7 A per volt |
| `servo.pwm_rate_hz` | 20000 | PWM and current loop rate (default 30000) |
| `servo.max_current_desired_rate` | 50000 A/s | Current slew (default 10000) |
| `servo.max_velocity_derate` | 0.5 rev/s | Motoring current reaches 0 at `max_velocity + derate` |
| `servo.default_velocity_limit`, `default_accel_limit` | nan | Required, see [velocity limits](#velocity-limits) |
| `servo.default_timeout_s` / `timeout_mode` | 0.1 s / 12 | Drive watchdog: zero velocity after 100 ms without commands |
| `servo.fault_temperature` | 75 °C | Default |
| `motor_position.commutation_source`, `output.source` | 0 | Onboard SPI encoder commutates and gives the output position |
| `motor_position.output.reference_source` | −1 | moteus does **not** use the AS5048B |
| `aux2.*`, `sources.1.*` | I2C 400 kHz, 0x40, 1 kHz poll, cpr 65536, PLL 10 Hz | AS5048B at the joint output |

### Per axis

| | Axis 1 | Axis 2 | Axis 3 | Axis 4 | Act. 5 / 6 |
|---|---|---|---|---|---|
| `rotor_to_output_ratio` | 0.166667 | 0.033333 | 0.087302 | 0.25 | 0.166667 |
| `output.sign` | −1 | 1 | 1 | 1 | −1 / 1 |
| `sources.1.sign` | 1 | 1 | 1 | 1 | 1 / −1 |
| `sources.1.i2c_device` | 1 | 0 | 0 | 0 | 0 |
| `position_min` / `max` [rev] | ±0.48611 | −0.444444 / 0.055556 | −0.333333 / 0.369444 | ±0.472222 | −0.802778 / 0.8055 |
| `max_velocity` [rev/s] | 0.6 | 0.4775 | 0.4775 | 0.4775 | 0.955 |
| `kp` [Nm/rev] | 2500 | 10000 | 10000 | 750 | 600 |
| `ki` [Nm/(rev·s)] | 500 | 2500 | 1000 | 100 | 50 |
| `kd` [Nm/(rev/s)] | 17 | 900 | 50 | 5 | 3 |
| `ilimit` [Nm] | 2 | 8 | 4 | 1 | 1 |
| `max_current_A` | 35 | 35 | 35 | 35 | 25 |
| `timeout_max_torque_Nm` | 8 | 30 | 12 | 5 | 5 |
| `pid_dq_hz`, `sources.0.pll_filter_hz` | 400 | 200 | 400 | 400 | 400 |
| `motor.Kv` (calibrated) | 143.97 | 134.80 | 143.53 | 131.03 | 156.39 / 155.54 |
| `motor.cogging_dq_scale` | 0 | 0 (table stored) | 0 | 0 | 0 |

Notes:

- Axis 2 was recalibrated on 2026-10-30 (Kv 141.8 → 134.8); the others keep their older calibration. Axis 4's Kv is about 9 % below axis 1 to 3, normal motor spread.
- Axis 1 limits are ±175°; its `max_velocity` is 1.2 × URDF = 0.5997, rounded.
- Wrist calibration: 28 poles, `phase_invert` 1, R 0.151 / 0.144 Ω (both 0.146 Ω cold), Kt ≈ 0.053 Nm/A at the motor, ≈ 0.32 Nm/A after 1:6.

### Wrist (actuator 5/6)

- **Torque.** Each actuator carries `(τ5 ± τ6) / 2`. 4 Nm on one joint needs ≈ 2 Nm (6.3 A) per motor, 4 Nm on both at once ≈ 4 Nm (12.6 A) on one motor.
- **Cooling.** Each motor needs its 35 mm fan: ≈ 9 to 10 A continuous with fans, only 4 to 4.5 A without (PETG mount near its 60 °C limit). The 25 A limit is a peak (≈ 140 W per motor). No motor thermistor, so nothing protects a stalled wrist without fans.
- **Stiffness.** A joint error moves both actuators, so the joint stiffness is 2 × `kp`.
- **Bevel ratio.** If the bevels are not 1:1, j6 and its limits scale with it. The xacro `ratio` param is not used by `DifferentialTransmission`.

## Why each value is set

### Encoders

- **Source 0, onboard AS5047 (rotor):** commutation and, through the gear ratio, the position loop. Much finer at the joint than the output encoder.
- **Source 1, AS5048B (joint output):** only tells where the joint is after power-on, since the rotor encoder is absolute over one rotor turn only.

moteus could resolve this itself (`reference_source = 1`), but then the encoder offset lives in the drive and a skipped belt tooth means rewriting the config. Instead `reference_source` stays −1 and `moteus_interface` reads the raw value on every `on_configure()`, applies the URDF `encoder_offset` and sets the position with `MakeOutputExact` ([details](../../src/moteus_interface/README.md#secondary-encoder-homing)). A skipped tooth is fixed by reconfiguring and, if needed, adjusting `encoder_offset`.

- `pullup 0`: the breakout has its own pull-ups.
- `sources.1.offset`: counts, set so the encoder reads near 0 at the mechanical zero; the rest is `encoder_offset`.
- `pll_filter_hz 10`: only used as a static value at startup, so noise matters, latency doesn't.
- `sources.1.sign`: all sources must count the same way; check by turning the joint and comparing both sources in `tview`.
- Wrist: drive 6 reads the joint 5 encoder and drive 5 the joint 6 encoder (`joint1/2_encoder_actuator` in the xacro), so moteus must never use them. `DifferentialTransmission::home()` combines both.

### Gearbox and direction

Axis 1 has no gravity load, 1:6 keeps it fast. Axis 2 carries the arm, 1:30. Axis 3 was designed as 1:12, but the output pulley was made smaller during assembly: 126:11 is the value in use (the report quotes ≈ 11.7). The wrist went from 1:4 / 1:5.5 to 1:6 for the MN5008.

`output.sign` matches the URDF direction (only axis 1 needs −1). Wrist: both drives positive must move j5 positive and leave j6; drive 5 positive and 6 negative must move j6 positive. On the arm that is −1 on drive 5, 1 on drive 6.

### Limits from the URDF

From the `<limit>` tags in `robotarm_description/urdf/robotarm_geometry.xacro`; recompute after a URDF change:

- `position_min/max = lower/upper / 2π`, no headroom.
- `max_velocity = 1.2 · velocity / 2π`.
- Wrist: the extremes of `a = j5 + j6`: −(114° + 175°) / 360° = −0.802778, (115° + 175°) / 360° = 0.805556 (stored 0.8055); `max_velocity = 1.2 · (2.5 + 2.5) / 2π = 0.955`. This diamond only catches gross errors, the joint limits are enforced by the planners.

### Velocity limits

- **`default_velocity_limit` / `default_accel_limit` = nan**: torque mode is position mode with `kp_scale = 0`, so the drive keeps a stale set point through a gc/impedance session, and the interface resyncs it once after a mode change. With a limit set, the drive ramps from the stale set point instead, which gave a torque spike and a hardware fault on the arm ([details](../../src/moteus_interface/README.md#setpoint-resync)). The ROS controllers already command smooth trajectories.
- **`max_velocity` / `max_velocity_derate`** is a current derating, not a speed limit: motoring current falls to 0 at `max_velocity + 0.5 rev/s` (≈ 1.1 rev/s axis 1, 0.98 axis 2 to 4, 1.45 wrist). Braking is never limited.

Without an acceleration limit a set point jump moves at full torque and winds up the integrator; `moteus_interface` never sends such jumps.

### Torque and timeout limits

**`max_current_A`** is the hard torque limit in every mode (lowered from 100 A on 2026-10-30). `Kt_out = (8.27 / Kv) / rotor_to_output_ratio`:

| Actuator | Kt_out [Nm/A] | URDF effort | `max_current_A` | Torque at limit |
|---|---|---|---|---|
| 1 | 0.345 | 8 Nm | 35 A | 12.1 Nm (1.5 ×) |
| 2 | 1.840 | 35 Nm | 35 A | 64.4 Nm (1.8 ×) |
| 3 | 0.660 | 15 Nm | 35 A | 23.1 Nm (1.5 ×) |
| 4 | 0.252 | 5 Nm | 35 A | 8.8 Nm (1.8 ×) |
| 5 / 6 | 0.317 / 0.319 | 4 Nm | 25 A | 7.9 Nm (2.0 ×) |

Every limit is above the URDF effort, so controllers and feedforward don't saturate in normal motion. Recheck after every recalibration (Kv changes Kt_out). The wrist effort is per actuator (4 Nm on both joints is 4 Nm on one actuator).

**`timeout_max_torque_Nm`** clamps the braking torque when the drive watchdog fires (no commands for 0.1 s): `timeout_mode` 12 commands zero velocity, only the damping acts. It must be above the worst-case gravity torque (otherwise the joint falls; above it, it still sags at ≈ `τ_g / kd`), below what belts and structure take, and reachable with `max_current_A`.

Worst-case gravity from the MuJoCo model (20000 random poses):

| Axis | 0 kg | 0.5 kg | 1 kg | Timeout torque |
|---|---|---|---|---|
| 1 | 0 | 0 | 0 | 8 |
| 2 | 18.5 | 21.7 | 25.0 | 30 |
| 3 | 4.6 | 6.4 | 8.1 | 12 |
| 4 | 0.4 | 0.9 | 1.4 | 5 |
| 5/6 (joint 5) | 0.4 | 0.9 | 1.4 | 5 per actuator (each sees ≤ 0.7) |

### Voltage and flux braking

24 V supply, the r4.11 is rated to 44 V. Braking regenerates and raises the bus. Above 27 V the drive adds d-axis current `i_d = −(V_bus − 27) / 0.06`, which makes no torque and heats the windings. The 8 V margin (default 3 V) keeps supply ripple from triggering it; 0.06 Ω is gentler than the default 0.025 Ω. Braking current is clamped to `max_current_A`, so at 25 to 35 A it saturates at 28.5 to 29.1 V and the bus can keep rising to the 35 V fault if the regenerated power exceeds what the motors dissipate (≈ 90 W each on axis 1 to 4, ≈ 140 W on the wrist). A hard stop of axis 2 from full speed was fine with the lower limits on 2026-10-30. The report's worst case (≈ 30 J in a full-speed stop) needs no brake resistor.

### Current loop and PWM

- `pid_dq_hz` and `sources.0.pll_filter_hz`: 400 Hz on every axis except axis 2, which runs 200 Hz since 2026-10-30. Halving them made axis 2's position and velocity much cleaner and the motor quieter, and allowed its high `kd`. Changeable without recalibrating (the firmware computes the current gains from `pid_dq_hz`, R and L).
- Slow loops (axis 1 to 3, a few Hz) don't care. The wrist loop (tens of Hz) vibrated violently with 200 Hz filters and `kp 1300 / kd 2` (the filter delay ate its phase margin), so the wrist stays at 400 Hz and was retuned to `kp 600 / kd 3`.
- `pwm_rate_hz 20000`: the 1 kHz loop over the fdcanusb was not stable at 30 kHz (commit `cd8fa64`). Lower PWM also frees drive CPU for CAN replies.

### Position PID

Gains are three to four orders above the moteus defaults because they act at the output. Tuning per axis in `tview`: `kp` up until stiff enough; `kd` from 1 % of `kp` until a released joint returns without overshoot; `ilimit` about 20 % above the expected static load, then `ki`.

**`ki` / `ilimit` are small on purpose.** `ff_controller` supplies gravity and inertia as `torque_ff`, so the integrator only covers model error, payload and friction. Before 2026-10-27 `ilimit` was up to 36 Nm and invited slow swinging. Without feedforward (PID hold in STOPPED) a joint sags until `kp` and the integrator carry it: about 0.5° on axis 2 with 0.5 kg in the worst pose.

**Axis 2 low-speed oscillation (2026-10-30).** Torque ripple locked to the motor angle shook axis 2 at low speed: 20 and 40 per rotor rev (20 pole pairs), 0.4 to 0.5 Nm at the output and growing with load and belt tension, plus slot cogging at 36 and 108. The cogging table removed the slot part, not the load dependent part. High `kd` helps most, since at the ripple frequency `kd · ω` exceeds `kp`: improving up to 1100, vibrating while moving at 1200 to 1300, so it is 900 for margin. Since 2026-12-18 the ripple learner (orders 20/36/40) handles both. Logging and FFT: [joint_state_log.py](../tuning/joint_state_log.py).

| Date | Axis 1 kp / kd | Axis 2 kp / kd | Axis 3 kp / kd | Axis 4 | Wrist |
|---|---|---|---|---|---|
| 2026-05-29 | 1000 / 5 | 1000 / 15 | 1000 / 15 | | |
| 2026-06-02 | 3000 / 5 | 12000 / 40 | 6000 / 10 | | |
| 2026-07-15, fw v1 | 5000 / 10 | 12000 / 40 | 6000 / 10 | | |
| 2026-10-24 | | | | 1000 / 5 | 1000 / 2 |
| 2026-10-25 | 5000 / 10 | 18000 / 40 (vibrated) | 10000 / 20 | | 1500 / 2 |
| 2026-10-27 | 2500 / 20 | 6000 / 260 | 10000 / 40 | | 1300 / 2 |
| 2026-10-30 (current) | 2500 / 17 | 10000 / 900 | 10000 / 50 | 750 / 5 | 600 / 3 |
