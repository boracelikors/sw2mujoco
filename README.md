# sw2mujoco

**Turns a SolidWorks robot into a URDF or a MuJoCo simulation, and checks it against your MATLAB
equations first.**

| Two-link arm, lifted by a PD controller | Cart that balances a pendulum |
|---|---|
| ![A two-link arm moves to its target](docs/two_link_arm_pd.gif) | ![A cart keeps the pole upright](docs/cart_pole_balance.gif) |

Written by Bora Celikors for robotics coursework at **Sabancı University**. It is a student
project, not an official product of the university.

## What it does

You have a robot as a drawing in SolidWorks and as equations in MATLAB. You want to simulate it.
sw2mujoco builds the robot from the drawing, compares it with your MATLAB files, and gives you the
model only if the two agree.

```mermaid
flowchart TB
    S["<b>SolidWorks</b><br>shape, mass,<br>inertia, joints"] --> C{"Do they<br>agree?"}
    M["<b>MATLAB</b><br>equations,<br>controller"] --> C
    C -- yes --> U["<b>robot.urdf</b><br>or <b>robot.xml</b>"]
    C -- no --> R["<b>report</b><br>what is wrong"]
```

`robot.urdf` is for ROS and many other programs. `robot.xml` is a finished MuJoCo simulation, with
videos and plots.

Why the check? A wrong model also moves, and it usually looks fine. You cannot see a link that is
2 cm too long, a forgotten inertia term or a flipped sign in a video. Here the lower arm was made
2 cm longer in SolidWorks, and nothing else was changed. The first number is from MATLAB, the second
from the drawing:

```text
  ok    upper_arm.mass = m1                                   5            5   error 0.0e+00
  WRONG lower_arm.mass = m2                                   4          4.2   error 5.0e-02   kg
  WRONG lower_arm.length = l2                               0.4         0.42   error 5.0e-02   m
FAILED
```

## How it works

1. **Read the drawing.** Through the SolidWorks API it takes the shape, mass, centre of mass and
   inertia of every part, and the mates between the parts. The drawing is not changed.
2. **Find the joints.** Every mate takes away some freedom of movement. What is left between two
   parts is computed with linear algebra: nothing left means one solid link, one rotation is a
   hinge, one translation is a slider.
3. **Write the model.** Links, joints and masses go into a URDF or into MuJoCo's own format. Gravity
   and friction come from your MATLAB file, because a drawing does not contain them.
4. **Compare it with MATLAB.** The file that was just written is loaded in MuJoCo and has to pass
   up to four checks:

   | Check | From the drawing | From your MATLAB files |
   |---|---|---|
   | Parameters | mass, length, centre of mass, inertia | your variables |
   | Equations | what MuJoCo computes at 50 random poses | D(q), C(q, q̇)q̇, g(q), tip position |
   | Free motion | MuJoCo simulation | your equations, integrated |
   | Controller | your controller drives the MuJoCo model | your controller with your equations |

5. **Keep it or refuse it.** If a check fails, there is no model, only a report with the wrong line.

MuJoCo works out the motion from the parts and joints alone and never sees your equations. So the
comparison tests both: the drawing and what you derived by hand. In the two examples the motions
differ by less than 10⁻¹⁰ rad or m.

## Install

You need Windows, SolidWorks, MATLAB on the `PATH`, and Python 3.11 or newer.

```powershell
git clone https://github.com/boracelikors/sw2mujoco
cd sw2mujoco
pip install .
```

## Use

Open SolidWorks and try an example. It takes about a minute:

```powershell
sw2mujoco mujoco examples/two_link_arm
```

For your own robot, go to its folder.

**1. Start.** This reads the drawing and writes a `project.toml`, which says what is what in the
drawing and in MATLAB:

```powershell
sw2mujoco new my_robot.SLDASM my_parameters.m
```

**2. Complete `project.toml`.** Most names are found by their values. Where that is not clear there
is a `"?"` for you to answer. To have equations and a controller checked, add them here as well.

```toml
"upper_arm.mass" = "m1"           # 5 kg in the drawing
"lower_arm.com" = "?"             # 0.2 m in the drawing; it could be w1 or lc2
```

**3. Take what you need:**

| Command | Result |
|---|---|
| `sw2mujoco urdf` | `robot.urdf`, meshes, report |
| `sw2mujoco mujoco` | `robot.xml`, meshes, videos, plots, data, report |
| `sw2mujoco view` | opens the model in the MuJoCo viewer |

The results are in `sw2mujoco_out`, in one folder for each format.

**Which one?** A URDF only describes the robot, and many programs can read it. `robot.xml` also has
the motors and the settings of the simulation, but only MuJoCo reads it. Take the URDF for ROS, and
`robot.xml` if you stay in MuJoCo.

All settings, options and results in detail: **[the guide](docs/guide.md)**.

## What is different from other tools

Other tools convert the drawing. This one also tells you whether the result is right.

| | [sw2robot](https://github.com/jsk-ros-pkg/solidworks_urdf_exporter2) | [solidworks_urdf_exporter](https://github.com/ros/solidworks_urdf_exporter) | sw2mujoco |
|---|---|---|---|
| Output | URDF, ROS packages, MuJoCo | URDF, ROS package | URDF, MuJoCo |
| Finds links and joints from the mates | yes | partly, link tree by hand | yes |
| Compares masses, lengths and inertias with MATLAB | no | no | **yes** |
| Compares your equations of motion | no | no | **yes** |
| Compares the simulated motion | no | no | **yes** |
| Tests your MATLAB controller on the model | no | no | **yes** |
| Refuses to write a wrong model | no | no | **yes** |
| Graphical editor | yes | yes | no |
| Complete ROS packages, simplified collision shapes, servo motors | yes | partly | no |

The columns about the other tools come from their documentation (sw2robot 0.5.25 and
solidworks_urdf_exporter 1.6.1, December 2026); I have not run them. If you only need a converter
with an editor, sw2robot does more.

## Limits

- Only hinges and sliders, in an open chain or tree. No closed loops, gears or cams.
- Gravity and friction exist only in MATLAB, so a wrong value there cannot be found.
- The simulation has no contacts, and it ignores joint limits.
- Equations have to be given as D, C q̇ and g. A single `ode45` function or a Simulink model cannot
  be read.
- Tested on Windows 11 with SolidWorks 2027 Student, MATLAB R2024b, MuJoCo 4.2 and Python 3.13. The
  URDF was also read by MATLAB's `importrobot` and by yourdfpy, but not yet tried in ROS.

## Tests

```powershell
pip install -e ".[test]"
pytest
```

They compare both formats with textbook equations and with MATLAB's own URDF reader, and then break
things on purpose: every mistake has to be found, in the right line. Tests that need MATLAB or
SolidWorks are skipped where these are missing.

## Licence

[MIT](LICENSE). The example drawings were made with a SolidWorks Student Edition, for academic use
only.
