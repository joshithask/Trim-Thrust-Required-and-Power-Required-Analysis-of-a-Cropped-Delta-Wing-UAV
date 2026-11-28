# Trim, Thrust Required and Power Required Analysis of a Cropped Delta Wing UAV

A MATLAB analysis of a cropped delta wing UAV (wing-alone configuration) in steady level flight. For each angle of attack from 0° to 12° (step 0.5°), the code computes the trim elevator deflection, lift and drag coefficients, flight velocity, thrust required and power required, along with the performance metrics C<sub>L</sub>/C<sub>D</sub> and C<sub>L</sub><sup>3/2</sup>/C<sub>D</sub>.

This was done as **Student Project Assignment 4** (Aircraft Performance & Flight Mechanics).

## Problem statement

| Parameter | Value |
|---|---|
| Root chord, C<sub>r</sub> | 0.9 m |
| Tip chord, C<sub>t</sub> | 0.15 m |
| Span, b | 1.5 m |
| Oswald efficiency factor, e | 0.89 |
| C<sub>D0</sub> | 0.03 |
| C<sub>m0</sub> | 0.01 |
| C<sub>Lα</sub> | 2.92 per rad |
| C<sub>Lδe</sub> | 0.265 per rad |
| C<sub>mα</sub> | −0.292 per rad |
| C<sub>mδe</sub> | −0.4 per rad |
| Mass | 3.5 kg |
| Air density (sea level) | 1.225 kg/m³ |
| g | 10 m/s² |

Derived geometry: taper ratio λ = 0.1667, planform area S = 0.7875 m², aspect ratio AR = 2.857, induced drag factor k = 0.1252, weight W = 35 N.

## Method

1. **Trim** (C<sub>m</sub> = 0):
   δ<sub>e,trim</sub> = −(C<sub>m0</sub> + C<sub>mα</sub>·α) / C<sub>mδe</sub>
2. **Lift coefficient:**
   C<sub>L</sub> = C<sub>L0</sub> + C<sub>Lα</sub>·α + C<sub>Lδe</sub>·δ<sub>e</sub>
3. **Velocity** from L = W: V = √(2W / (ρ·S·C<sub>L</sub>))
4. **Drag polar:** C<sub>D</sub> = C<sub>D0</sub> + k·C<sub>L</sub>²
5. **Thrust required:** T<sub>r</sub> = ½·ρ·V²·S·C<sub>D</sub>
6. **Power required:** P<sub>r</sub> = T<sub>r</sub>·V
7. **Metrics:** C<sub>L</sub>/C<sub>D</sub> and C<sub>L</sub><sup>3/2</sup>/C<sub>D</sub>

The script also checks that L = W and T<sub>r</sub> = W·C<sub>D</sub>/C<sub>L</sub> at every point (errors are of the order of 10⁻¹⁴ N).

## Key results

| Condition | α (deg) | V (m/s) | Value |
|---|---|---|---|
| Maximum C<sub>L</sub>/C<sub>D</sub> (best range) | 10.0 | 12.26 | 8.158 |
| Minimum thrust required | 10.0 | 12.26 | 4.29 N |
| Maximum C<sub>L</sub><sup>3/2</sup>/C<sub>D</sub> (within the sweep) | 12.0 | 11.21 | 6.117 |
| Minimum power required (within the sweep) | 12.0 | 11.21 | 48.74 W |

- The trim elevator deflection falls linearly with α, from +1.43° at 0° to −7.33° at 12°.
- The maximum of C<sub>L</sub>/C<sub>D</sub> matches the analytical value (C<sub>L</sub> = √(C<sub>D0</sub>/k) ≈ 0.49, α ≈ 10.2°).
- The endurance optimum (C<sub>L</sub> ≈ 0.85, α ≈ 17.7°, P<sub>r</sub> ≈ 46 W) lies **outside** the 0° to 12° sweep, so the 12° values are the edge of the range, not a true maximum.

## Repository structure

```
.
├── cropped_delta_uav_performance.m   # MATLAB script (analysis + plots)
├── uav_performance_results.csv       # Results table (output of the script)
├── figures/                          # The 8 result plots
├── report/                           # Full project report (Word / PDF)
└── README.md
```

## How to run

1. Open `cropped_delta_uav_performance.m` in MATLAB (R2021b or later recommended; MATLAB Online also works).
2. Click **Run**.
3. The script will:
   - print the geometry values, the verification check, the results table and the key performance points in the Command Window,
   - save the results to `uav_performance_results.csv`,
   - open eight figures.

To change an input, edit the "Given data" section at the top of the script. To sweep a different range, edit `alpha_deg = 0:0.5:12;`.

## Figures

| | |
|---|---|
| Trim angle of attack vs velocity | Trim elevator deflection vs angle of attack |
| Lift coefficient vs angle of attack | Drag coefficient vs angle of attack |
| Thrust required vs velocity | Power required vs velocity |
| C<sub>L</sub>/C<sub>D</sub> vs angle of attack | C<sub>L</sub><sup>3/2</sup>/C<sub>D</sub> vs angle of attack |

To show them in this README, add the image files to `figures/` and embed them like this:

```
![Thrust required vs velocity](figures/thrust_required_vs_velocity.png)
```

## Assumptions and limitations

- C<sub>L0</sub> = 0, because it is not given in the problem statement.
- Constant aerodynamic coefficients and a linear lift curve.
- Parabolic drag polar with constant C<sub>D0</sub> and k.
- Stall is not modelled, so results at higher α are idealised.
- Points with C<sub>L</sub> < 0.05 (α = 0° and 0.5°) give unrealistically high velocities. They stay in the table (`Usable = 0`) but are left out of the plots and the optimum search.

## Author

JOSHITHA S K(9125110024)
B.E. Aerospace Engineering, KCG College of Technology, Anna University, Chennai
