# Inverted Pendulum Controller

A MATLAB simulation of a cart-pole (inverted pendulum) system. The model describes the cart's horizontal motion and the pendulum's angular motion. The project includes an exact nonlinear plant model, a partial feedback-linearization (PFL) controller, LQR or pole-placement gain design, plots, and animations.

## Files

- `pendcart.m` — nonlinear equations of motion for the cart-pole system.
- `drawpend.m` — draws the cart, wheels, and pendulum for a given state.
- `pflcontrol.m` — calculates the virtual state-feedback command and converts it to physical cart force using the collocated PFL law.
- `simpend.m` — designs the LQR and pole-placement gains, runs open- and closed-loop simulations, verifies the PFL relation, and plots/animates the results.

## Model and state

The state is `[x; x_dot; phi; phi_dot]`, where `x` is cart position, `x_dot` is cart velocity, `phi` is pendulum angle, and `phi_dot` is angular velocity. The model uses `phi = 0` for the upright position, with positive angles leaning left. Gravity `g` is supplied as a positive magnitude.

The nonlinear plant function is called as:

```matlab
dx = pendcart(state, m, M, l, g, b, u)
```

Here `m` is the pendulum mass, `M` is the cart mass, `l` is the pivot-to-mass distance, `g` is gravitational acceleration, `b` is the cart damping coefficient, and `u` is the horizontal input force.

The controller computes a virtual acceleration command `v = -K(state - yref)` and applies an exact PFL law so the cart acceleration satisfies `x_ddot = v`.

## Run the simulation

1. Open MATLAB and set the current folder to this directory.
2. Run:

   ```matlab
   simpend
   ```

The script uses `ode45` over 30 seconds. Default physical parameters are `m = 0.5 kg`, `M = 5 kg`, `l = 1 m`, `g = 9.81 m/s^2`, and `b = 1 N s/m`. It selects LQR by default; change `controllerType` in `simpend.m` to `'PolePlacement'` to use the pole-placement gain instead.

## Requirements

- MATLAB with `ode45`, standard plotting functions, and Control System Toolbox functions `ctrb`, `lqr`, and `place`.

## License

No license has been specified yet.
