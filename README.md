# sw2mujoco

Takes a mechanism from MATLAB and SolidWorks to MuJoCo **and checks the two against each other on
the way**. The shape and the masses come from the drawing, the equations and the controller from
your MATLAB files. If a mass, a length, a term of an equation or the motion does not agree, it
names the wrong one and writes no model.

| | Two-link arm | Cart with a pendulum |
|---|---|---|
| Free swing | ![Two-link arm falling](docs/two_link_arm.gif) | ![Cart with a swinging pendulum](docs/cart_pole.gif) |
| With the controller | ![PD control lifts the arm](docs/two_link_arm_pd.gif) | ![The cart balances the pole upright](docs/cart_pole_balance.gif) |

In the second row MuJoCo moves the model, and the torque comes from the controller running in
MATLAB.

Written by Bora Celikors for robotics coursework at **Sabancı University**. It is a student
project, not an official product of the university.

## Why

In a robotics course the same mechanism often exists three times: as a CAD drawing, as equations
derived by hand in MATLAB, and as a simulation. Converters take you from the drawing to the
simulation, but a wrong model also moves, and it usually looks fine. A 2 cm longer link, a
forgotten inertia term or a flipped sign is invisible in a video.

MuJoCo works out the motion from the parts and joints alone. It never sees your equations. So the
two are independent, and comparing them tests both: the drawing **and** the hand derivation.

## What is different from other tools

| | [sw2robot](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2) | [solidworks_urdf_exporter](https://github.com/ros/solidworks_urdf_exporter) | sw2mujoco |
|---|---|---|---|
| Links and joints | found from the mates | link tree set up by hand, joint axes can be generated | found from the mates |
| Output | URDF, ROS packages, MuJoCo | URDF, ROS package | MuJoCo |
| Compares mass, length, centre of mass and inertia with your MATLAB file | no | no | **yes** |
| Compares D(q), C(q, q̇)q̇, g(q) and forward kinematics with your MATLAB functions | no | no | **yes** |
| Compares the simulated motion with your equations, and checks the energy balance | no | no | **yes** |
| Runs your MATLAB controller on the MuJoCo model and compares that motion too | no | no | **yes** |
| Refuses to write a model that fails | no | no | **yes** |
| Graphical editor | yes, in the browser | yes, inside SolidWorks | no |
| Joint limits, coupled joints, collision shapes, servo motors | yes | partly | no, only plain torque motors |
| Works without SolidWorks | yes, after reading or from STEP | no | only from a saved reading |

The columns about the other tools come from their documentation (sw2robot 0.5.25 and
solidworks_urdf_exporter 1.6.1, looked up in December 2026); I have not run them. If you need a
robot for ROS, or an editor, sw2robot is the better choice. If you have equations and want to know
whether they describe your drawing, use this one.

## What it does

1. **Reads the drawing** through the SolidWorks API: shape, mass, centre of mass, full inertia
   tensor and mates. The file is never changed.
2. **Finds the joints.** Every mate removes some of the freedom of two parts. What is left is
   computed with linear algebra: parts that cannot move relative to each other become one link, a
   remaining rotation becomes a hinge, a remaining translation a slider.
3. **Writes the MuJoCo model** with the masses and inertias of SolidWorks. Friction and gravity
   come from your MATLAB file, because a drawing does not contain them.
4. **Compares the parameters** with the variables of your MATLAB file.
5. **Compares the equations.** MATLAB runs your functions at 50 random poses and speeds, and
   MuJoCo computes the same terms at the same poses. Every entry is measured against its own
   size, so a mistake in a small term cannot hide behind a big one.
6. **Compares the motion.** MATLAB integrates your equations, MuJoCo simulates the model, both
   from the same start. The energy lost must also equal the work of the joint friction.
7. **Runs your controller**, if you have one. MATLAB simulates it with your equations, then the
   same MATLAB code drives the MuJoCo model, and the two motions are compared.
8. **Writes** the model, plots, videos and a report.

If one of the steps 4 to 7 fails, the program stops with exit code 1 and leaves only the report.

### When something is wrong

The lower arm of the example was made 2 cm longer in SolidWorks, and nothing else was changed:

```text
Parameters: the drawing against the MATLAB file
  ok    upper_arm.mass = m1                                   5            5   error 0.0e+00
  ...
  WRONG lower_arm.mass = m2                                   4          4.2   error 5.0e-02   kg
  WRONG lower_arm.length = l2                               0.4         0.42   error 5.0e-02   m
  WRONG lower_arm.com = lc2                                 0.2         0.21   error 5.0e-02   m
  WRONG lower_arm.inertia = I2                        0.0566667      0.06524   error 1.5e-01   kg m²
  ...
FAILED
```

If the drawing is right and one equation is wrong, only that equation is marked. Leaving `I2` out
of the off-diagonal term of the inertia matrix gives one line, `WRONG inertia`, with the entry
(1,2) and the pose where the difference is largest.

### When everything agrees

The two-link arm, with MATLAB in the left column and MuJoCo in the right one:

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

Motion: with the controller
  ok    q1, largest difference                         0.378062     0.378062   error 1.7e-14
  ok    q2, largest difference                        0.0715058    0.0715058   error 1.3e-14
  ok    work of the q1 motor                            44.1259      44.1259   error 1.9e-14
  ok    work of the q2 motor                             7.5974       7.5974   error 8.2e-15
  ok    energy lost + motor work = friction work        16.5316      16.5316   error 2.5e-11

PASSED
```

The cart that balances the pole, positions on the left and motor force on the right:

![MuJoCo and the MATLAB equations give the same curves](docs/cart_pole_balance.png)

## Install

You need Windows, SolidWorks, MATLAB on the `PATH`, and Python 3.11 or newer.

```powershell
git clone https://github.com/boracelikors/sw2mujoco
cd sw2mujoco
pip install .
```

## Use

SolidWorks must be running. Try the example first:

```powershell
sw2mujoco run examples/two_link_arm/project.toml
```

The results are in `sw2mujoco_out` next to the project file:

| File | Content |
|---|---|
| `robot.xml`, `meshes/` | the MuJoCo model; it exists only if no check failed |
| `report.md` | joints, links and every comparison |
| `swing.mp4`, `swing.png`, `swing.csv` | the free swing |
| `controlled.mp4`, `controlled.png`, `controlled.csv` | the motion with your controller |
| `cad.json` | what was read from the drawing |

Open the model in the MuJoCo viewer:

```powershell
sw2mujoco view examples/two_link_arm/sw2mujoco_out/robot.xml
```

### Your own mechanism

**1. Draw it.** Fix the base. Use ordinary mates, for example concentric and coincident for a
hinge. If a mate only holds the arm in its starting position, give it a clear name. Set the
material of every part.

**2. See what the program finds:**

```powershell
sw2mujoco inspect my_robot.SLDASM --pose-mate Start_pose
```

**3. Write a `project.toml`** that says which name in the drawing is which variable in MATLAB:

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

[matlab]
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

The equations can be functions or plain expressions, as in
[`examples/cart_pole`](examples/cart_pole/project.toml). Your MATLAB files are run in a temporary
copy and are not changed.

### Your controller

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
- **The model gets a motor for each joint.** In your own MuJoCo program you set the torque with
  `data.ctrl`.

What this check tells you: your controller works on the model made from the drawing, not only on
the equations it was designed with. What it does not tell you: whether it is a good controller.
Both sides run the same code, so a mistake in it is the same on both sides.

### Quantities of a link

What can be compared for a link:

| Name | Meaning |
|---|---|
| `mass` | mass of all parts of the link |
| `length` | distance from its joint axis to the next one, or to the tip |
| `com` | distance from its joint axis to the centre of mass |
| `inertia` | about the centre of mass, around the direction of the joint axis |
| `size_x`, `size_y`, `size_z` | outer size of its main part, in the axes of that part |

The tolerance is 0.1 % for parameters and equations, and 0.001 rad or 0.001 m for the motion. Both
can be changed: `[checks] tolerance = 1e-3`, `swing_tolerance = 1e-3`.

### Without MATLAB or SolidWorks

- `--no-cad` uses the last reading of the drawing. The examples contain one, so they run without
  SolidWorks. If the drawing has changed since, you get a warning.
- `--no-matlab`, or a computer without MATLAB, uses a small built-in reader for the parameter
  file. It understands numbers, arithmetic and matrices, and refuses anything else instead of
  guessing. The equations and the controller cannot be checked then, and the result says so:
  `PASSED, but not everything was checked`.

## Limits

- Hinges and sliders in an open chain or tree. Closed loops (four-bar linkages, parallel robots),
  gears, cams and screws are refused with a message.
- Wrong mates give wrong joints. The comparison shows it, but only for what you compare.
- Friction is viscous. No contacts between parts, no joint limits.
- Gravity and friction exist only in the MATLAB file. A wrong value there is used on both sides,
  and no comparison can find it.
- Motors are ideal: the torque of the controller acts on the joint directly. Limits, gears and
  delays have to be in your controller code.
- Equations have to be given as D, C q̇ and g. A single function for `ode45`, or a Simulink model,
  cannot be read.
- Flexible subassemblies have to be made rigid or dissolved.
- Tested with SolidWorks 2027 (Student Edition), MATLAB R2024b, MuJoCo 4.2 and Python 3.13 on
  Windows 11. Other versions may work, but I have not tried them.

## Tests

```powershell
pip install -e ".[test]"
pytest
```

The tests build the examples, compare them with textbook equations, and then break things on
purpose: a wrong mass, a wrong inertia, a missing term, a wrong sign, a wrong axis, a changed
drawing, a controller that fails. Each mistake must be found, and in the right line. Tests that
need MATLAB or SolidWorks are skipped where these are missing.

## Licence

[MIT](LICENSE). The example drawings were made with a SolidWorks Student Edition, for academic use
only.
