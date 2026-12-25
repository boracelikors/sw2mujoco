# The project file

`project.toml` says which name in the drawing is which variable in MATLAB. `sw2mujoco new` writes
the first version. Complete examples: [two_link_arm](../examples/two_link_arm/project.toml),
[cart_pole](../examples/cart_pole/project.toml).

## Before you start: the drawing

- Fix the base.
- Use ordinary mates, for example concentric and coincident for a hinge.
- If a mate only holds the arm in its starting position, give it a clear name and tell the program:
  `sw2mujoco new my_robot.SLDASM my_parameters.m --pose-mate Start_pose`
- Set the material of every part. Masses and inertias come from there.

The file is never changed.

## Every setting

```toml
[cad]
assembly = "my_robot.SLDASM"
up = "y"                          # axis of the drawing that points up
pose_mates = ["Start_pose"]       # mates that only hold the drawn position
tip = "tool_tip"                  # optional: part whose origin is the tool tip

[[joint]]                         # one for each joint, in the order of q
name = "q1"
link = "upper_arm"                # the link that this joint moves
damping = "B(1,1)"                # viscous friction, a MATLAB expression
# drawn_at = "pi/6"               # value of q1 in the drawing, if it is not 0
# axis = "-"                      # if your positive direction is the other one
# limits = [-1.5, 1.5]            # rad or m; a slider in a URDF should have them

[matlab]                          # leave it out to convert without checking
folder = "matlab"
parameters = "my_parameters.m"
# stop_before = "simulate_it"     # ignore the file from this line on
gravity = "g_c"

[matlab.compare]                  # name in the drawing = MATLAB expression
"upper_arm.mass" = "m1"
"upper_arm.length" = "l1"

[matlab.equations]                # D(q) q̈ + C(q, q̇) q̇ + g(q) + friction = 0
inertia = "inertia_matrix(q)"
coriolis = "coriolis_matrix(q, qd) * qd"
gravity = "gravity_vector(q)"
tip = "tip_position(q)"           # optional
tip_axes = "xy"                   # axes of the drawing that tip_position returns

[matlab.controller]               # optional
torque = "my_controller(t, q, qd)"
# sample_time = 0.005             # s, if it does not run at every step of 0.001 s
# start = [0, 0]                  # if it is not the start below
# duration = 4

[simulation]
start = [0, 0]                    # rad or m; the drawn position if left out
duration = 8
```

The equations can be functions or plain expressions, as in the cart_pole example. Your MATLAB files
are run in a temporary copy and are not changed.

## What can be compared for a link

| Name | Meaning |
|---|---|
| `mass` | mass of all parts of the link |
| `length` | distance from its joint axis to the next one, or to the tip |
| `com` | distance from its joint axis to the centre of mass |
| `inertia` | about the centre of mass, around the direction of the joint axis |
| `size_x`, `size_y`, `size_z` | outer size of its main part, in the axes of that part |

The tolerance is 0.1 % for parameters and equations, and 0.001 rad or 0.001 m for the motion. Both
can be changed: `[checks] tolerance = 1e-3`, `swing_tolerance = 1e-3`.

## Your controller

`torque` is a function or an expression in `t`, `q` and `qd`. It returns one value for each joint,
in N m or, for a slider, in N; a joint without a motor gets 0. Whatever your parameter file defines
can be used, for example a gain matrix `K`. The cart with the pendulum needs one line:

```toml
torque = "[-K*([q; qd] - [0; pi; 0; 0]); 0]"
```

- **It is not translated.** MuJoCo asks a running MATLAB for the torque at every sample. This
  matters for an unstable system: a recorded torque would let the pole fall over.
- **It may have a memory.** Integral action with `persistent` or `global` variables works, because
  each of the two simulations starts in a new state. Set `sample_time` to the step that your code
  assumes.
- **The torque is held between two samples**, as on a real microcontroller. With `ode45` the
  controller acts continuously, so your own plot can differ a little if the sample time is long.
- **`robot.xml` gets a motor for each joint.** In your own MuJoCo program you set the torque with
  `data.ctrl`. A URDF has no motors; the program that loads it adds them.

What this check tells you: your controller works on the model made from the drawing, not only on
the equations it was designed with. What it does not tell you: whether it is a good controller.
Both sides run the same code, so a mistake in it is the same on both sides.

## Without MATLAB or SolidWorks

- `--no-cad` uses the last reading of the drawing. The examples contain one, so they run without
  SolidWorks. If the drawing has changed since, you get a warning.
- `--no-matlab`, or a computer without MATLAB, uses a small built-in reader for the parameter
  file. It understands numbers, arithmetic and matrices, and refuses anything else instead of
  guessing. The equations and the controller cannot be checked then, and the result says so:
  `PASSED, but not everything was checked`.
