# Inverted Pendulum Controller

A MATLAB simulation of a cart-pole (inverted pendulum) system. The model describes the cart's horizontal motion and the pendulum's angular motion, while `drawpend.m` visualizes the system during simulation.

> **Current behavior:** `simpend.m` runs an open-loop simulation with zero applied force (`u = 0`). Despite the repository name, a feedback controller has not yet been implemented.

## Files

- `pendcart.m` — nonlinear equations of motion for the cart-pole system.
- `drawpend.m` — draws the cart, wheels, and pendulum for a given state.
- `simpend.m` — sets the physical parameters, integrates the dynamics with `ode45`, and animates the result.

## Model and state

The state is

```text
[x; x_dot; phi; phi_dot]
```

where `x` is cart position, `x_dot` is cart velocity, `phi` is the pendulum angle, and `phi_dot` is angular velocity. The model uses `phi = 0` for the upright position, with positive angles leaning left. Gravity `g` is supplied as a positive magnitude.

The dynamics function has the interface:

```matlab
dx = pendcart(state, m, M, l, g, b, u)
```

Here `m` is the pendulum mass, `M` is the cart mass, `l` is the pivot-to-mass distance, `g` is gravitational acceleration, `b` is the cart damping coefficient, and `u` is the horizontal input force.

## Run the simulation

1. Open MATLAB and set the current folder to the directory containing these files.
2. Run:

   ```matlab
   simpend
   ```

The script uses `ode45` over 30 seconds with a 0.1-second output interval and animates the trajectory. Its default parameters are `m = 0.5`, `M = 5`, `l = 1`, `g = 9.81`, and `b = 1`; the initial state is `[0; 0; 0; 0.5]`.

To experiment with a different input, change the final argument in the `pendcart` call in `simpend.m`. Implementing a feedback controller would replace the current constant input with a control law based on the state.

## Requirements

- MATLAB with `ode45` and standard plotting functions.

## License

No license has been specified yet.
