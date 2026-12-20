# Joint inertia and damping ballpark

Snapshot of the joint space mass matrix `M(q)` of the MuJoCo model, sampled 2026-10-11 with [mass_matrix_sampling.py](mass_matrix_sampling.py), to pick `joint_damping` and `hold_stiffness` from a target damping ratio. The Cartesian counterpart (`Λ(q)` at the TCP) is [task_space_inertia.md](task_space_inertia.md).

## Method

Per joint the controller is close to a mass-spring-damper around the hold anchor:

```
M_ii(q)·q̈ + D·q̇ + K·(q − q_anchor) = τ_ext

ω_n = sqrt(K / M_ii)          ζ = D / (2·sqrt(K·M_ii))
D   = 2·ζ·sqrt(K·M_ii)        T = M_ii / D     (decay with damping only)
```

`M(q)` from `mujoco.mj_fullM` includes the armature. 2000 poses uniform within the joint limits (seed 0); some self-collide, so the spread is a bit wide.

> [!NOTE]
> The tables use the armature **estimates** below. Since 2026-10-22 the URDF has its own values (axis1 to 6: 0.00693, 0.178, 0.0254, 0.00299, 0.000991, 0.000991 kg·m²), which a rerun uses by default. The wrist rows were sampled with an old 1:4 estimate (7.2e-4) and are too light.

### Armature estimates

| Joint | Rotor inertia | Ratio | Armature |
|---|---|---|---|
| axis1 to 4 | 1.8e-4 kg·m² (LA8308, estimate) | 6, 30, 11.45, 4 | 6.5e-3, 0.162, 2.4e-2, 2.9e-3 |
| axis5, axis6 | 2.0 to 2.5e-5 kg·m² (estimate) | 6 | 1.6e-3 (1.4 to 1.8e-3) |

**Wrist differential.** Both motors drive both joints, `θ_a = N·(q5 + q6)`, `θ_b = N·(q5 − q6)`, so the rotor energy is `½·(2·J·N²)·(q̇5² + q̇6²)`: each wrist joint sees **2·J·N²**, no cross term. The URDF `<armature>` needs this full value; `rotor_inertia · ratio²` gives only half.

## Results, no tool

| Joint | Armature | M_ii min | median | max | max/min | Armature share |
|---|---|---|---|---|---|---|
| axis1 | 0.00648 | 0.0782 | 0.357 | 0.97 | 12.4 | 2 % |
| axis2 | 0.162 | 0.476 | 0.788 | 0.977 | 2.05 | 21 % |
| axis3 | 0.0236 | 0.114 | 0.139 | 0.154 | 1.36 | 17 % |
| axis4 | 0.00288 | 0.00764 | 0.0113 | 0.0128 | 1.67 | 26 % |
| axis5 | 0.00072 | 0.0063 | 0.0063 | 0.0063 | 1.00 | 11 % |
| axis6 | 0.00072 | 0.000746 | 0.000746 | 0.000746 | 1.00 | 97 % |

kg·m². Normalized off-diagonal coupling `max|M_ij| / sqrt(M_ii·M_jj)`: median 0.54, max 0.71. With the `axis_triad` tool the arm joints change by a few percent, axis5 by +22 %.

Against the gains at the time (`joint_damping: [4.0, 6.0, 2.0, 0.4, 0.08, 0.002]`, `hold_stiffness: [100, 100, 60, 20, 2, 0]`), lightest to heaviest pose:

| Joint | ζ | f_n hold [Hz] | M/D release [ms] | D·dt/M_min | D for ζ = 0.7 | D for ζ = 1 |
|---|---|---|---|---|---|---|
| axis1 | 0.20 to 0.72 | 1.6 to 5.7 | 20 to 242 | 0.102 | 3.91 to 13.8 | 5.59 to 19.7 |
| axis2 | 0.30 to 0.43 | 1.6 to 2.3 | 79 to 163 | 0.025 | 9.66 to 13.8 | 13.8 to 19.8 |
| axis3 | 0.33 to 0.38 | 3.1 to 3.7 | 57 to 77 | 0.035 | 3.65 to 4.26 | 5.22 to 6.09 |
| axis4 | 0.40 to 0.51 | 6.3 to 8.1 | 19 to 32 | 0.105 | 0.547 to 0.707 | 0.782 to 1.01 |
| axis5 | 0.36 | 2.8 | 79 | 0.025 | 0.157 | 0.225 |
| axis6 | | | 373 | 0.005 | | |

`dt` = 2 ms (500 Hz).

## Takeaways

- **The damping then was about half of critical** (ζ 0.3 to 0.5). ζ ≈ 0.7 at the median pose needs about 1.5 to 2× the values: `[8, 12, 4, 0.65, 0.16]`.
- **Only axis1 varies strongly with the pose**, 12× (0.08 kg·m² folded, 0.97 stretched), so a constant D gives ζ from 0.2 to 0.72. Computing D from `M_ii(q)` online keeps ζ constant; the other joints vary at most 2×.
- **Armature matters most on axis2 and the wrist**: about 20 % of axis2, almost all of axis6 (the link is tiny and the differential doubles the reflected inertia). The LA8308 rotor value is an estimate; measuring it moves axis2 the most.
- **The joints are strongly coupled** (up to 0.7), so the per joint view is a ballpark. Cartesian damping should use `Λ = (J·M⁻¹·Jᵀ)⁻¹`.
- **500 Hz is not the limit at these gains** (`D·dt/M_min` ≤ 0.1). Delay, velocity noise and gearbox compliance will be; find it by raising K until a joint chatters, then back off about 3×.

## Push test in the sim

`ros2 run robotarm_mujoco push_test` measures the response instead ([usage](../../src/robotarm_mujoco/README.md#push-test)). Results 2026-10-11 with `hold_stiffness: [20, 50, 30, 4, 1, 1]`, `joint_damping: [5.5, 12.5, 4.0, 0.42, 0.16, 0.055]`:

- Every joint that responded on its own settled without overshoot in 0.25 to 0.4 s (expected ζ 0.8 to 1.0).
- axis1, sideways wrist push: ζ 0.71 measured, 0.71 expected.
- axis5, 0.049 Nm: 0.0488 rad deflection, exactly `τ / K`, back without overshoot in 0.38 s.

## Rerun the sampling

Needs the sourced workspace. Reads `sim_params.yaml` and `controllers.yaml` from the source tree:

```bash
python3 docs/dynamics/mass_matrix_sampling.py --tool none            # or --tool axis_triad
```

The tables above used `--armature axis1=6.48e-3 axis2=0.162 axis3=2.36e-2 axis4=2.88e-3 axis5=7.2e-4 axis6=7.2e-4`. Other options: `--samples`, `--zeta 0.5 0.7 1.0`, `--rate`, `--seed`, `--params`, `--controllers`.
