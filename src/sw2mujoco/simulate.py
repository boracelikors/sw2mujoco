"""Load a written model in MuJoCo and move it: gravity, viscous joint friction and, if there is a
controller, motors. Data, plot and video."""
from dataclasses import dataclass

import mujoco
import numpy as np

from .errors import ModelError

BLUE, ORANGE, INK, MUTED, GRID = '#257de0', '#f47230', '#191919', '#666666', '#e6e6e6'
WIDTH, HEIGHT, FPS = 1280, 720, 50
_FORCE = {'rad': 'N m', 'm': 'N'}           # unit of the motor of a joint


@dataclass
class Motion:
    step: float
    t: np.ndarray
    q: np.ndarray                            # (steps, joints), rad or m, project order
    energy: np.ndarray                       # kinetic + potential, J
    kinetic: np.ndarray
    friction: np.ndarray                     # energy taken by the joint friction so far, J
    units: list
    torque: np.ndarray                       # (steps, joints), N m or N; zero without a controller
    work: np.ndarray                         # (steps, joints), energy given by the motors so far, J


def load(path, robot, motors):
    """Compile robot.xml or robot.urdf as the MATLAB equations see it: without joint limits.
    Also returns the MuJoCo address of every joint, in project order."""
    try:
        spec = mujoco.MjSpec.from_file(str(path))
        if motors and not spec.actuators:    # a URDF cannot hold motors
            for name in robot.names:
                spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
        model = spec.compile()
    except ValueError as e:
        raise ModelError(f'MuJoCo does not accept the model: {e}') from None
    model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_LIMIT | mujoco.mjtDisableBit.mjDSBL_CONTACT
    return model, np.array([model.joint(n).qposadr[0] for n in robot.names])


def simulate(robot, model, addresses, start, duration, controller=None, sample_time=0):
    """Simulate from rest; controller(t, q, qd) gives the joint torques, held for sample_time."""
    data = mujoco.MjData(model)
    data.qpos[addresses] = start
    dofs = [model.joint(name).dofadr[0] for name in robot.names]
    h = model.opt.timestep
    n = round(duration / h) + 1
    q, qd, torque = np.zeros((3, n, len(addresses)))
    energy = np.zeros((n, 2))
    for k in range(n):
        mujoco.mj_forward(model, data)
        if controller and k % round(sample_time / h) == 0:
            data.ctrl[:] = controller(k * h, data.qpos[addresses], data.qvel[dofs])
        q[k], qd[k], energy[k] = data.qpos[addresses], data.qvel[dofs], data.energy
        torque[k] = data.ctrl if controller else 0
        mujoco.mj_step(model, data)
    moved = np.diff(q, axis=0)
    # friction takes the integral of damping * qd^2: Simpson's rule in every step, with the speed in
    # the middle that fits the distance. It stays exact when a switching torque makes qd zigzag.
    middle = (6 * moved / h - qd[1:] - qd[:-1]) / 4
    taken = (qd[1:]**2 + 4 * middle**2 + qd[:-1]**2) / 6 * h @ model.dof_damping[dofs]
    friction = np.concatenate([[0], np.cumsum(taken)])
    work = np.zeros_like(q)                  # exact, because the torque is constant in every step
    work[1:] = np.cumsum(torque[:-1] * moved, axis=0)
    units = ['rad' if j.type == 'hinge' else 'm' for j in robot.joints]
    return Motion(h, np.arange(n) * h, q, energy.sum(1), energy[:, 1], friction, units, torque, work)


def save_csv(path, project, result):
    names = [f'{j.name}_{u}' for j, u in zip(project.joints, result.units)]
    columns = [result.t, result.q, result.energy]
    header = ['t_s', *names, 'energy_J']
    if result.torque.any():
        columns.append(result.torque)
        header += [f'{j.name}_{_FORCE[u].replace(" ", "")}'
                   for j, u in zip(project.joints, result.units)]
    np.savetxt(path, np.column_stack(columns)[::10], delimiter=',', header=','.join(header),
               comments='', fmt='%.9g')


def plot(path, project, result, q, torque=None):
    """One row per joint: position and, with a controller, torque. The MATLAB curves (q and torque,
    or None) lie under the MuJoCo lines where both agree."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    n, columns = len(project.joints), 1 if torque is None else 2
    fig, axes = plt.subplots(n, columns, figsize=(9 if columns == 1 else 12, 2.6 * n + 0.7),
                             sharex=True, squeeze=False, layout='constrained')

    def draw(ax, theirs, ours, title, unit):
        if theirs is not None:
            ax.plot(result.t[::10], theirs, color=ORANGE, lw=6, alpha=.45,
                    solid_capstyle='round', label='MATLAB equations')
        ax.plot(result.t, ours, color=BLUE, lw=2, label='MuJoCo')
        ax.set_title(title, loc='left', color=INK, fontsize=11)
        ax.set_ylabel(unit, color=MUTED)
        ax.grid(color=GRID, lw=1)
        ax.set_axisbelow(True)
        ax.spines[:].set_visible(False)
        ax.tick_params(colors=MUTED, length=0)

    for i, joint in enumerate(project.joints):
        scale, unit = (180 / np.pi, '°') if result.units[i] == 'rad' else (1000, ' mm')
        end = round(result.q[-1, i] * scale, 1) + 0.0
        draw(axes[i, 0], None if q is None else q[:, i] * scale, result.q[:, i] * scale,
             f'{joint.name}: ends at {end}{unit}', f'{joint.name} ({unit.strip()})')
        if torque is not None:
            peak, unit = np.abs(result.torque[:, i]).max(), _FORCE[result.units[i]]
            used = f'at most {peak:.3g} {unit}' if peak else 'not used'
            draw(axes[i, 1], torque[:, i], result.torque[:, i],
                 f'motor of {joint.name}: {used}', unit)
    for ax in axes[-1]:
        ax.set_xlabel('time (s)', color=MUTED)
    if len(axes[0, 0].lines) > 1:
        fig.legend(*axes[0, 0].get_legend_handles_labels(), loc='outside upper right', ncols=2,
                   frameon=False, labelcolor=MUTED)
    fig.savefig(path, dpi=130)
    plt.close(fig)


def video(path, model, addresses, result):
    import imageio.v2 as imageio

    data = mujoco.MjData(model)
    every = round(1 / FPS / result.step)
    frames = result.q[::every]
    camera = _camera(model, data, addresses, frames)
    with mujoco.Renderer(model, HEIGHT, WIDTH) as renderer, \
            imageio.get_writer(path, fps=FPS, codec='libx264', quality=8,
                               macro_block_size=8) as writer:
        for q in frames:
            data.qpos[addresses] = q
            mujoco.mj_forward(model, data)
            renderer.update_scene(data, camera)
            writer.append_data(renderer.render())


def _camera(model, data, addresses, frames):
    """A fixed camera that keeps the whole motion in the picture."""
    low, high = np.full(3, np.inf), np.full(3, -np.inf)
    for q in frames[::10]:
        data.qpos[addresses] = q
        mujoco.mj_forward(model, data)
        # half extents of every part's box along the world axes
        middle, half = model.geom_aabb[:, :3], model.geom_aabb[:, 3:]
        turn = data.geom_xmat.reshape(-1, 3, 3)
        centre = data.geom_xpos + np.einsum('gij,gj->gi', turn, middle)
        reach = np.einsum('gij,gj->gi', np.abs(turn), half)
        low, high = np.minimum(low, (centre - reach).min(0)), np.maximum(high, (centre + reach).max(0))
    camera = mujoco.MjvCamera()
    camera.lookat[:] = (low + high) / 2
    size = high - low
    # look at the broader side, slightly from above
    camera.azimuth, camera.elevation = (75 if size[0] >= size[1] else 165), -12
    half = np.tan(np.radians(model.vis.global_.fovy / 2))
    camera.distance = 1.2 * max(size[2] / 2 / half, max(size[:2]) / 2 / half * HEIGHT / WIDTH) \
        + min(size[:2]) / 2
    return camera
