# sw2mujoco

**SolidWorks drawing + MATLAB files in. URDF or MuJoCo simulation out.** On the way the two are
checked against each other: if a mass, a length, a term of an equation or the motion does not
agree, it names the wrong one and writes no model.

```text
SolidWorks  shape, mass, inertia, joints ─┐             ┌─ sw2mujoco urdf    → robot.urdf
                                          ├─ compare ───┤
MATLAB      parameters, equations,        │             └─ sw2mujoco mujoco  → robot.xml,
            friction, controller ─────────┘                                    videos, plots
```

| | Two-link arm | Cart with a pendulum |
|---|---|---|
| Free swing | ![Two-link arm falling](docs/two_link_arm.gif) | ![Cart with a swinging pendulum](docs/cart_pole.gif) |
| With the controller | ![PD control lifts the arm](docs/two_link_arm_pd.gif) | ![The cart balances the pole upright](docs/cart_pole_balance.gif) |

Written by Bora Celikors for robotics coursework at **Sabancı University**. It is a student
project, not an official product of the university.

## Install

You need Windows, SolidWorks, MATLAB on the `PATH`, and Python 3.11 or newer.

```powershell
git clone https://github.com/boracelikors/sw2mujoco
cd sw2mujoco
pip install .
```

## Use

Open SolidWorks, then go to the folder of your robot.

**1. Start a project.** This reads the drawing, finds the joints and writes a `project.toml`:

```powershell
sw2mujoco new my_robot.SLDASM my_parameters.m
```

Most of the file is filled in already, also which MATLAB variable is which mass or length. Where
that is not clear there is a `"?"`, with the number from the drawing next to it:

```toml
"upper_arm.mass" = "m1"           # 5 kg in the drawing
"lower_arm.com" = "?"             # 0.2 m in the drawing; it could be w1 or lc2
```

**2. Answer the `"?"`**, and add your equations and your controller if you have them. Everything
that can be in the file: [docs/project_file.md](docs/project_file.md).

**3. Take what you need**, one of them or both:

| Command | You get | In `sw2mujoco_out/` |
|---|---|---|
| `sw2mujoco urdf` | the robot for ROS, MATLAB, MuJoCo and others | `urdf/`: `robot.urdf`, meshes, report |
| `sw2mujoco mujoco` | the finished simulation | `mujoco/`: `robot.xml`, meshes, videos, plots, data, report |

Each folder is complete, so you can move it or send it. `sw2mujoco view` opens the result in the
MuJoCo viewer.

To try it without a drawing of your own:

```powershell
sw2mujoco mujoco examples/two_link_arm
```

### URDF or MuJoCo?

MuJoCo is a simulator. A URDF is a file that describes a robot, and many programs read it. MuJoCo
has its own format too, MJCF, and that is what `robot.xml` is.

| | `robot.urdf` | `robot.xml` |
|---|---|---|
| Links, joints, masses, inertias, shapes, joint friction | yes | yes |
| Motors, gravity, time step, light | no, a URDF has no place for them ¹ | yes |
| Opens in | ROS, MATLAB, MuJoCo and many others | MuJoCo |

¹ Gravity and time step are in an extra element that only MuJoCo reads.

For a ROS package, `sw2mujoco urdf --package my_robot` writes the mesh paths as
`package://my_robot/meshes/...`. With `--collision` the meshes are used as collision shapes as well.

## Why check?

In a robotics course the same mechanism often exists three times: as a CAD drawing, as equations
derived by hand in MATLAB, and as a simulation. Converters take you from the drawing to the
simulation, but a wrong model also moves, and it usually looks fine. A 2 cm longer link, a
forgotten inertia term or a flipped sign is invisible in a video.

MuJoCo works out the motion from the parts and joints alone. It never sees your equations. So the
two are independent, and comparing them tests both: the drawing **and** the hand derivation.

| Check | Drawing side | MATLAB side |
|---|---|---|
| Parameters | mass, length, centre of mass, inertia from SolidWorks | your variables |
| Equations | MuJoCo at 50 random poses and speeds | your D(q), C(q, q̇)q̇, g(q) and tip position |
| Free swing | MuJoCo simulation, and its energy balance | your equations, integrated |
| Controller | your MATLAB code drives the model in MuJoCo | the same code with your equations |

The checks use the written file itself, `robot.urdf` or `robot.xml`. If one fails, the program stops
with exit code 1 and leaves only the report.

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

If the drawing is right and one equation is wrong, only that equation is marked, with the matrix
entry and the pose where the difference is largest.

### When everything agrees

The two-link arm, with MATLAB in the left column and MuJoCo in the right one:

```text
Equations: MuJoCo against the MATLAB functions
  ok    inertia = inertia_matrix(q)                    0.216667     0.216667   error 1.6e-13
  ok    coriolis = coriolis_matrix(q, qd) * qd          0.24235      0.24235   error 2.1e-15
  ok    gravity = gravity_vector(q)                     4.50849      4.50849   error 9.1e-16
  ok    tip = tip_position(q)                          0.779034     0.779034   error 7.4e-16
...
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

## What is different from other tools

| | [sw2robot](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2) | [solidworks_urdf_exporter](https://github.com/ros/solidworks_urdf_exporter) | sw2mujoco |
|---|---|---|---|
| Output | URDF, ROS packages, MuJoCo | URDF, ROS package | URDF, MuJoCo |
| Links and joints | found from the mates | link tree set up by hand, joint axes can be generated | found from the mates |
| Compares mass, length, centre of mass and inertia with your MATLAB file | no | no | **yes** |
| Compares D(q), C(q, q̇)q̇, g(q) and forward kinematics with your MATLAB functions | no | no | **yes** |
| Compares the simulated motion with your equations, and checks the energy balance | no | no | **yes** |
| Runs your MATLAB controller on the model and compares that motion too | no | no | **yes** |
| Refuses to write a model that fails | no | no | **yes** |
| Graphical editor | yes, in the browser | yes, inside SolidWorks | no |
| Coupled joints, simplified collision shapes, servo motors, complete ROS packages | yes | partly | no |
| Works without SolidWorks | yes, after reading or from STEP | no | only from a saved reading |

The columns about the other tools come from their documentation (sw2robot 0.5.25 and
solidworks_urdf_exporter 1.6.1, looked up in December 2026); I have not run them. If you only need
a converter with an editor, sw2robot does more. If you have equations and want to know whether they
describe your drawing, use this one.

## Limits

- Hinges and sliders in an open chain or tree. Closed loops (four-bar linkages, parallel robots),
  gears, cams and screws are refused with a message.
- Wrong mates give wrong joints. The comparison shows it, but only for what you compare.
- Gravity and friction exist only in the MATLAB file. A wrong value there is used on both sides,
  and no comparison can find it. Friction is viscous.
- The checks know no contacts and no joint limits, because your equations do not either. Limits
  that you give are written into the model, and you get a warning if the motion leaves them.
- Motors are ideal. In the URDF, effort and velocity limits are 1000000, which means "no limit".
- Equations have to be given as D, C q̇ and g. A single function for `ode45`, or a Simulink model,
  cannot be read.
- Flexible subassemblies have to be made rigid or dissolved.
- Tested with SolidWorks 2027 (Student Edition), MATLAB R2024b, MuJoCo 4.2 and Python 3.13 on
  Windows 11. The URDF was also read by MATLAB's `importrobot` and by yourdfpy. I have not tried
  it in ROS itself.

## Tests

```powershell
pip install -e ".[test]"
pytest
```

The tests build the examples and random robots in both formats, compare them with textbook equations
and with MATLAB's own URDF reader, and then break things on purpose: a wrong mass, a missing term, a
wrong sign, a changed drawing, a controller that fails. Each mistake must be found, and in the right
line. Tests that need MATLAB or SolidWorks are skipped where these are missing.

## Licence

[MIT](LICENSE). The example drawings were made with a SolidWorks Student Edition, for academic use
only.
