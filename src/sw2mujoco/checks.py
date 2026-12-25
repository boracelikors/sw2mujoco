"""The comparisons between the drawing, the written model and the user's MATLAB files."""
from dataclasses import dataclass

import mujoco
import numpy as np

from .errors import ModelError
from .robot import BASE, TIP

UNITS = {'mass': 'kg', 'com': 'm', 'length': 'm', 'inertia': 'kg m²'}


@dataclass
class Row:
    name: str
    matlab: float                            # for a matrix or vector: the entry with the largest error
    cad: float
    error: float                             # relative
    ok: bool
    note: str = ''


@dataclass
class Check:
    title: str
    rows: list
    skipped: str = ''                        # why it was not run

    @property
    def ok(self):
        return not self.skipped and all(r.ok for r in self.rows)


def parameters(robot, project, matlab):
    """Masses, lengths, centres of mass and inertias: drawing against MATLAB variables."""
    check = Check('Parameters: the drawing against the MATLAB file', [])
    if not project.compare:
        check.skipped = 'no [matlab.compare] in the project file'
        return check
    for key, expression in project.compare.items():
        link, _, what = key.rpartition('.')
        cad, value = robot.quantity(link, what), matlab.number(expression)
        # a distance that should be zero is measured against the size of the link
        smallest = 1e-12 if what in ('mass', 'inertia') else 1e-3 * robot.sizes[link].max()
        error = abs(cad - value) / max(abs(value), smallest)
        check.rows.append(Row(f'{key} = {expression}', value, cad, error,
                              error <= project.tolerance, UNITS.get(what, 'm')))
    return check


def random_poses(project, seed=0):
    """Joint positions and velocities that visit the whole range, always the same ones."""
    rng = np.random.default_rng(seed)
    shape = (project.poses, len(project.joints))
    return rng.uniform(-np.pi, np.pi, shape), rng.uniform(-3, 3, shape)


def equations(robot, project, model, addresses, matlab, q, qd):
    """The user's D(q), C(q, qd) qd, g(q) and tip position against MuJoCo at the same poses.

    MuJoCo derives these terms from the parts and joints of the drawing. It never sees the
    MATLAB equations, so agreement at random poses means that the hand derivation is right.
    """
    check = Check('Equations: MuJoCo against the MATLAB functions', [])
    if not project.equations:
        check.skipped = 'no [matlab.equations] in the project file'
        return check
    if not matlab.equations:
        check.skipped = 'MATLAB was not run, only the parameters could be read'
        return check
    theirs = matlab.equations
    ours = mujoco_terms(robot, model, addresses, q, qd)
    names = [j.name for j in project.joints]
    for key in ('inertia', 'coriolis', 'gravity', 'tip'):
        if key not in theirs:
            continue                         # only the tip is optional
        a, b = theirs[key], ours.get(key)
        if key == 'tip':
            if robot.tip is None:
                raise ModelError('[matlab.equations] has a tip, but [cad] tip names no component')
            b = b[:, ['xyz'.index(c) for c in project.tip_axes]]
        if key != 'inertia':
            a = a.reshape(len(a), -1)
        if a.shape != b.shape:
            raise ModelError(f'MATLAB {key} "{project.equations[key]}" has size '
                             f'{a.shape[1:]}, expected {b.shape[1:]}')
        gap = np.where(np.isfinite(a), np.abs(a - b), np.inf) / _scale(key, a, b, ours['inertia'])
        worst = np.unravel_index(np.argmax(gap), gap.shape)
        error = float(gap[worst])
        entry = ','.join(str(i + 1) for i in worst[1:])
        at = ', '.join(f'{n}={v:.3g}' for n, v in zip(names, q[worst[0]]))
        check.rows.append(Row(f'{key} = {project.equations[key]}', float(a[worst]), float(b[worst]),
                              error, error <= project.tolerance, f'entry ({entry}) at {at}'))
    return check


def _scale(key, a, b, inertia):
    """Size of every entry over all poses, so that a small entry is checked as strictly as a big
    one. Entries that are zero everywhere get a small size from the inertia, or rounding errors
    would look like mistakes."""
    largest = np.fmax(np.abs(a), np.abs(b))
    if key == 'tip':
        return max(np.nanmax(largest), 1e-9)
    root = np.sqrt(np.einsum('kii->ki', inertia).max(0))
    smallest = np.outer(root, root) if key == 'inertia' else root * root.max()
    return np.maximum(np.nanmax(largest, axis=0), 1e-6 * smallest)


def mujoco_terms(robot, model, addresses, q, qd):
    """Inertia matrix, Coriolis/centrifugal and gravity forces, and tip in the drawing's frame."""
    data = mujoco.MjData(model)
    dofs = np.array([model.joint(n).dofadr[0] for n in robot.names])
    out = dict(inertia=[], coriolis=[], gravity=[], tip=[])
    full = np.zeros((model.nv, model.nv))
    for pose, velocity in zip(q, qd):
        data.qpos[addresses], data.qvel[:] = pose, 0
        mujoco.mj_forward(model, data)
        gravity = data.qfrc_bias.copy()      # joint forces that hold the arm still
        mujoco.mj_fullM(model, data, full)
        out['inertia'].append(full[np.ix_(dofs, dofs)].copy())
        out['gravity'].append(gravity[dofs])
        if robot.tip is not None:
            frame = data.body(BASE)          # the tip is a site in robot.xml, a body in a URDF
            tip = data.site(TIP) if model.nsite else data.body(TIP)
            out['tip'].append(frame.xmat.reshape(3, 3).T @ (tip.xpos - frame.xpos))
        data.qvel[dofs] = velocity
        mujoco.mj_forward(model, data)
        out['coriolis'].append((data.qfrc_bias - gravity)[dofs])
    return {k: np.array(v) for k, v in out.items()}


def swing(project, result, matlab):
    """The free motion: MuJoCo against the user's equations, and the energy balance."""
    check = Check('Motion: the free swing', [])
    if matlab is not None and matlab.swing is not None:
        check.rows += _positions(project, result, matlab.swing)
    check.rows.append(_energy('energy lost = work of the joint friction', result))
    return check


def controlled(project, result, matlab):
    """The motion with the user's controller in both programs, and the work of every motor.

    Work and not torque, because a controller that switches (sliding mode) may switch one step
    earlier or later after a rounding error, without any effect on the motion.
    """
    check = Check('Motion: with the controller', _positions(project, result, matlab.controlled))
    size = max(np.abs(matlab.work).max(), np.ptp(result.kinetic), 1e-12)
    for i, joint in enumerate(project.joints):
        ours, theirs = result.work[::10, i], matlab.work[:, i]
        gap = np.abs(ours - theirs) / size
        k = int(np.argmax(np.where(np.isfinite(gap), gap, np.inf)))
        error = float(gap[k])
        check.rows.append(Row(f'work of the {joint.name} motor', float(theirs[-1]), float(ours[-1]),
                              error, error <= project.tolerance, 'J at the end'))
    check.rows.append(_energy('energy lost + motor work = friction work', result))
    return check


def _positions(project, result, theirs):
    """The largest difference of every joint position."""
    rows, ours = [], result.q[::10]
    gap = np.abs(ours - theirs)
    gap = np.where(np.isfinite(gap), gap, np.inf)
    for i, joint in enumerate(project.joints):
        k = int(np.argmax(gap[:, i]))
        error = float(gap[k, i])
        rows.append(Row(f'{joint.name}, largest difference', float(theirs[k, i]), float(ours[k, i]),
                        error, error <= project.swing_tolerance,
                        f'at t = {k * 10 * result.step:.2f} s, in {result.units[i]}'))
    return rows


def _energy(name, result):
    """What the mechanism has lost and the motors have given must be the work of the friction."""
    motors = result.work.sum(1)
    lost, friction = result.energy[0] - result.energy + motors, result.friction
    size = max(np.abs(lost - motors).max(), np.abs(motors).max(), np.ptp(result.kinetic), 1e-12)
    k = int(np.argmax(np.abs(lost - friction)))
    error = float(abs(lost[k] - friction[k]) / size)
    return Row(name, float(friction[-1]), float(lost[-1]), error, error <= 1e-3, 'J at the end')
