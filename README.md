# Cart--Inverted Pendulum: PFL with LQR and Pole Placement

This folder contains the MATLAB implementation for the SCE 507 project on
partial feedback linearization (PFL) of a nonlinear cart--inverted pendulum.
The exact nonlinear plant is used for simulation. LQR and pole-placement
controllers are designed for the local partially linearized model.

## Project files

| File | Purpose |
|---|---|
| `simpend.m` | Interactive open-loop and closed-loop simulation, plots, and animations. The controller can be selected inside the script. |
| `simpend_report.m` | Runs the complete report evaluation and exports the numerical tables and figures to `results/`. |
| `pendcart.m` | Exact nonlinear cart--pendulum plant equations. |
| `pflcontrol.m` | PFL law that converts the virtual cart-acceleration input into the physical actuator force. |
| `drawpend.m` | Animation of the cart and pendulum using the report's angle convention. |
| `results/` | Generated CSV tables and PNG figures. It is created automatically when `simpend_report.m` is run. |

Keep the five MATLAB files in the same folder.

## Software requirement

- MATLAB
- Control System Toolbox, used for `lqr`, `place`, `ctrb`, and `obsv`

No Simulink model is required.

## Running the code

### Interactive simulation and animation

Open the project folder in MATLAB and run:

```matlab
simpend
```

This script simulates both the zero-input nonlinear plant and one selected
closed-loop controller. By default, it displays the open-loop
falling-pendulum animation followed by the closed-loop recovery animation.

The interactive closed-loop controller is selected near the beginning of
`simpend.m` using exactly one of:

```matlab
controllerType = 'LQR';
```

or

```matlab
controllerType = 'PolePlacement';
```

Run `simpend.m` once with each selection to view the LQR and pole-placement
closed-loop animations. This manual choice affects only the interactive
demonstration. It does not affect the report results because
`simpend_report.m` evaluates both controllers automatically in the same run.

Animation display is controlled by:

```matlab
showOpenLoopAnimation = true;
showClosedLoopAnimation = true;
```

Set either flag to `false` to skip that animation. Increasing
`animation_step` skips more frames and makes the animation faster.

### Reproducing the report results

Run:

```matlab
simpend_report
```

The script creates `results/` if necessary and saves all CSV and PNG outputs
there. Output paths are constructed relative to `simpend_report.m`, so the
results do not depend on MATLAB's current working directory.

The report script does not animate by default because it runs many evaluation
cases. To animate one nominal report case, set:

```matlab
animate_nominal = true;
animation_controller = 1; % 1 = LQR, 2 = pole placement
```

## State and angle convention

The state vector is

```text
z = [x; x_dot; phi; phi_dot]
```

- `x` is positive to the right.
- `phi = 0` is the upright equilibrium.
- `theta = pi + phi`, where `theta` is measured from the downward vertical.
- Positive `phi` represents a leftward lean near upright.
- Gravity is entered as the positive magnitude `g = 9.81 m/s^2`.

## Main generated figures

| Filename | Intended content |
|---|---|
| `Cart_pendulum.png` | Geometry and free-body diagram. |
| `open_loop.png` | Exact nonlinear zero-input response. |
| `linear_vs_nonlinear.png` | Open-loop trajectory comparison between the exact nonlinear plant and the local upright linearization. |
| `model_validity_acceleration.png` | Acceleration-map comparison showing the global limitations of the upright linearization. |
| `nominal_comparison.png` | Nominal LQR versus pole-placement response. |
| `reference_tracking.png` | Constant cart-reference tracking. |
| `disturbance_comparison.png` | Force-pulse disturbance rejection. |
| `saturation_comparison.png` | Requested/applied force and state response with saturation. |
| `angle_sweep.png` | Recovery result versus initial pendulum angle. |

## Generated numerical tables

`simpend_report.m` exports:

```text
nominal_results.csv
tracking_results.csv
disturbance_results.csv
saturation_results.csv
uncertainty_results.csv
nonideal_results.csv
angle_sweep_results.csv
large_angle_results.csv
direct_linear_lqr_results.csv
```

These files contain the quantitative values used for the report comparisons.

## Notes on interpretation

- The PFL cancellation is exact only for the nominal model when actuator
  saturation is inactive.
- LQR and pole-placement gains are designed using the local PFL model, but all
  reported time simulations use the exact nonlinear plant.
- The animations provide a qualitative check. Conclusions should be based on
  the saved state histories, control signals, and numerical performance data.

## Source acknowledgement

The basic cart--pendulum simulation and animation structure was adapted from
the MATLAB companion code for *Data-Driven Science and Engineering* by
S. L. Brunton and J. N. Kutz. The plant equations, angle convention, PFL law,
controller implementation, evaluation cases, and report-generation code were
revised for this project.
