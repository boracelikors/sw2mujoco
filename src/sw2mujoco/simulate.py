"""Free motion in MuJoCo: gravity and viscous joint friction, no motors. Data, plot and video."""
from dataclasses import dataclass

import mujoco
import numpy as np

BLUE, ORANGE, INK, MUTED, GRID = '#257de0', '#f47230', '#191919', '#666666', '#e6e6e6'
WIDTH, HEIGHT, FPS = 1280, 720, 50


@dataclass
class Swing:
    step: float
    t: np.ndarray
    q: np.ndarray                            # (steps, joints), rad or m, project order
    energy: np.ndarray                       # kinetic + potential, J
    kinetic: np.ndarray
    friction: np.ndarray                     # energy taken by the joint friction so far, J
    units: list


def simulate(robot, project, model, addresses, start):
    data = mujoco.MjData(model)
    data.qpos[addresses] = start
    n = round(project.duration / model.opt.timestep) + 1
    q, power, energy = np.zeros((n, len(addresses))), np.zeros(n), np.zeros((n, 2))
    for k in range(n):
        mujoco.mj_forward(model, data)
        q[k], energy[k] = data.qpos[addresses], data.energy
        power[k] = model.dof_damping @ data.qvel**2
        mujoco.mj_step(model, data)
    h = model.opt.timestep
    friction = np.concatenate([[0], np.cumsum((power[1:] + power[:-1]) / 2 * h)])
    units = ['rad' if j.type == 'hinge' else 'm' for j in robot.joints]
    return Swing(h, np.arange(n) * h, q, energy.sum(1), energy[:, 1], friction, units)


def save_csv(path, project, result):
    names = [f'{j.name}_{u}' for j, u in zip(project.joints, result.units)]
    np.savetxt(path, np.column_stack([result.t, result.q, result.energy])[::10], delimiter=',',
               header=','.join(['t_s', *names, 'energy_J']), comments='', fmt='%.9g')


def plot(path, project, result, matlab):
    """One panel per joint; the MATLAB equations lie under the MuJoCo line where both agree."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    n = len(project.joints)
    fig, axes = plt.subplots(n, 1, figsize=(9, 2.6 * n + 0.7), sharex=True, squeeze=False,
                             layout='constrained')
    for i, ax in enumerate(axes[:, 0]):
        scale, unit = (180 / np.pi, '°') if result.units[i] == 'rad' else (1000, ' mm')
        if matlab is not None and matlab.swing is not None:
            ax.plot(result.t[::10], matlab.swing[:, i] * scale, color=ORANGE, lw=6, alpha=.45,
                    solid_capstyle='round', label='MATLAB equations')
        ax.plot(result.t, result.q[:, i] * scale, color=BLUE, lw=2, label='MuJoCo')
        end = round(result.q[-1, i] * scale, 1) + 0.0
        ax.set_title(f'{project.joints[i].name}: ends at {end}{unit}',
                     loc='left', color=INK, fontsize=11)
        ax.set_ylabel(f'{project.joints[i].name} ({unit.strip()})', color=MUTED)
        ax.grid(color=GRID, lw=1)
        ax.set_axisbelow(True)
        ax.spines[:].set_visible(False)
        ax.tick_params(colors=MUTED, length=0)
    axes[-1, 0].set_xlabel('time (s)', color=MUTED)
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
