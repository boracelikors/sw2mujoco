# Guide

The [README](../README.md) says what sw2mujoco does and how it works. This page has the details.

- [The drawing](#the-drawing)
- [The project file](#the-project-file)
- [What can be compared](#what-can-be-compared)
- [Your controller](#your-controller)
- [The results](#the-results)
- [URDF options](#urdf-options)
- [Without MATLAB or SolidWorks](#without-matlab-or-solidworks)
- [Limits in detail](#limits-in-detail)

## The drawing

- Fix the base.
- Use ordinary mates, for example concentric and coincident for a hinge.
- If a mate only holds the arm in its starting position, give it a clear name and tell the program:
  `sw2mujoco new my_robot.SLDASM my_parameters.m --pose-mate Start_pose`
- Set the material of every part. Masses and inertias come from there.

The file is never changed.

## The project file

`project.toml` says which name in the drawing is which variable in MATLAB. `sw2mujoco new` writes
the first version. Complete examples: [two_link_arm](../examples/two_link_arm/project.toml),
[cart_pole](../examples/cart_pole/project.toml).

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

## What can be compared

For every link, under `[matlab.compare]`:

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

## The results

Everything is in `sw2mujoco_out`, next to the project file. The folders `urdf` and `mujoco` are
complete, so you can move them or send them.

| File | Content |
|---|---|
| `urdf/robot.urdf`, `mujoco/robot.xml` | the model; it exists only if no check failed |
| `meshes/` | the shapes of the parts |
| `report.md` | joints, links and every comparison |
| `swing.mp4`, `swing.png`, `swing.csv` | the free motion (only `mujoco`) |
| `controlled.mp4`, `controlled.png`, `controlled.csv` | the motion with your controller (only `mujoco`) |
| `drawing/` | what was read from SolidWorks |

The free motion of the two examples:

| Two-link arm | Cart with a pendulum |
|---|---|
| ![Two-link arm falling](two_link_arm.gif) | ![Cart with a swinging pendulum](cart_pole.gif) |

A plot, here `controlled.png` of the cart that balances the pole: positions on the left, motor force
on the right. The wide line is MATLAB, the thin one MuJoCo.

![MuJoCo and the MATLAB equations give the same curves](cart_pole_balance.png)

The report of the two-link arm, with MATLAB in the left column and MuJoCo in the right one:

```text
Equations: MuJoCo against the MATLAB functions
  ok    inertia = inertia_matrix(q)                    0.216667     0.216667   error 1.6e-13
  ok    coriolis = coriolis_matrix(q, qd) * qd          0.24235      0.24235   error 2.1e-15
  ok    gravity = gravity_vector(q)                     4.50849      4.50849   error 9.1e-16
  ok    tip = tip_position(q)                          0.779034     0.779034   error 7.4e-16

Motion: the free swing
  ok    q1, largest difference                         -1.78425     -1.78425   error 1.1e-13
  ok    q2, largest difference                       -0.0260958   -0.0260958   error 4.8e-14
  ok    energy lost = work of the joint friction        39.7305      39.7305   error 3.8e-11
```

The numbers are the ones where the difference is largest; for energy and work, those at the end. If
one equation is wrong, only that equation is marked, with the matrix entry and the pose. In a script, use the exit code: 0 passed,
1 a check failed, 2 something in the files has to be fixed first.

## URDF options

- `--package my_robot` writes the mesh paths as `package://my_robot/meshes/...`, for a ROS package.
- `--collision` uses the meshes as collision shapes as well.

A URDF has no place for motors, gravity and the time step. Gravity and time step are in an extra
element that only MuJoCo reads. Every joint has the effort and velocity limit 1000000, which means
"no limit"; put in the numbers of your motors if you have them.

## Without MATLAB or SolidWorks

- `--no-cad` uses the last reading of the drawing. The examples contain one, so they run without
  SolidWorks. If the drawing has changed since, you get a warning.
- `--no-matlab`, or a computer without MATLAB, uses a small built-in reader for the parameter
  file. It understands numbers, arithmetic and matrices, and refuses anything else instead of
  guessing. The equations and the controller cannot be checked then, and the result says so:
  `PASSED, but not everything was checked`.

## Limits in detail

- Closed loops (four-bar linkages, parallel robots), gears, cams and screws are refused with a
  message. Flexible subassemblies have to be made rigid or dissolved.
- Wrong mates give wrong joints. The comparison shows it, but only for what you compare.
- Gravity and friction exist only in the MATLAB file. A wrong value there is used on both sides,
  and no comparison can find it. Friction is viscous.
- The checks know no contacts and no joint limits, because your equations do not either. `limits`
  are written into the model, and you get a warning if the motion leaves them.
- Motors are ideal: the torque of the controller acts on the joint directly. Limits, gears and
  delays have to be in your controller code.
