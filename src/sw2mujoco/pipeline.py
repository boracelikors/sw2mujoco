"""The way from a drawing to a checked model. It is the same for a URDF and for MuJoCo."""
import hashlib
import json
import sys
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from . import checks, matlab, project, report, simulate, urdf
from .errors import ModelError
from .mesh import mass_properties, read_stl
from .robot import build_robot


def results_folder(project_file):
    return project_file.parent / 'sw2mujoco_out'


def read_drawing(path, out):
    if sys.platform != 'win32':
        raise ModelError('reading a drawing needs Windows and SolidWorks; use --no-cad with a '
                         'saved reading')
    from .solidworks import read_assembly
    print(f'reading {path.name} from SolidWorks')
    out.mkdir(parents=True, exist_ok=True)
    return read_assembly(path, out)


@dataclass
class Built:
    """A written model with its checks. The file exists only if no check failed."""
    setup: project.Project
    folder: Path
    path: Path
    matlab: matlab.MatlabResult | None
    model: object = None
    addresses: np.ndarray | None = None
    results: list = field(default_factory=list)
    motions: dict = field(default_factory=dict)      # name -> simulate.Motion

    @property
    def good(self):
        return all(c.ok or c.skipped for c in self.results)


def build(path, mode, write, saved_reading=False, use_matlab=True):
    """Read the drawing, write the model with write(robot, setup, number, folder) and compare that
    file with MATLAB. `path` is the project file or its folder, `mode` names the result folder."""
    setup = project.load(path / 'project.toml' if path.is_dir() else path)
    folder = results_folder(setup.path) / mode
    _remove_results(folder)

    cad, drawing = _drawing(setup, saved_reading)
    robot = build_robot(cad, drawing, setup)
    q, qd = checks.random_poses(setup)
    result = _matlab(setup, use_matlab, q, qd)

    def number(expression):
        return result.number(expression) if result else float(expression)

    built = Built(setup, folder, write(robot, setup, number, folder), result)
    finished = False
    try:
        built.model, built.addresses = simulate.load(built.path, robot, setup.controller)
        if result:
            built.results += [
                checks.parameters(robot, setup, result),
                checks.equations(robot, setup, built.model, built.addresses, result, q, qd)]
        if built.good:
            _move(built, robot, [number(j.drawn_at) for j in setup.joints])
        finished = built.good
    finally:
        if not finished:
            _remove_results(folder)

    warnings = _warnings(setup, cad, drawing, robot, built.motions, mode)
    (folder / 'report.md').write_text(
        report.markdown(built, robot, warnings), encoding='utf-8')
    print(report.console(built.results, warnings))
    if not finished:
        built.motions.clear()
    return built


def _remove_results(folder):
    """Never leave the results of an earlier or a wrong model behind."""
    folder.mkdir(parents=True, exist_ok=True)
    for pattern in ('robot.*', 'report.md', 'swing.*', 'controlled.*', 'meshes/*.stl'):
        for file in folder.glob(pattern):
            try:
                file.unlink()
            except PermissionError:
                raise ModelError(f'{file} is open in another program; close it first') from None


def _drawing(setup, saved_reading):
    folder = results_folder(setup.path) / 'drawing'
    if not saved_reading:
        return read_drawing(setup.assembly, folder), folder
    saved = folder / 'cad.json'
    if not saved.is_file():
        raise ModelError(f'{saved} not found: run once with SolidWorks first')
    cad = json.loads(saved.read_text(encoding='utf-8'))
    if cad['assembly'] != setup.assembly.name:
        raise ModelError(f'{saved} was read from {cad["assembly"]}')
    return cad, folder


def _matlab(setup, use_matlab, q, qd):
    """Values, equations and motions from the MATLAB files; None if the project has none."""
    if setup.matlab is None:
        for expression in setup.expressions:
            try:
                float(expression)
            except ValueError:
                raise ModelError(f'"{expression}" in {setup.path.name}: without a [matlab] section '
                                 'gravity, damping and drawn_at must be numbers') from None
        return None
    if not (use_matlab and matlab.available()):
        return matlab.read_parameters(setup)
    print('running the MATLAB files')
    return matlab.run(setup, q, qd)


def _move(built, robot, drawn):
    """Simulate the free swing, then the motion with the controller; compare each with MATLAB."""
    setup, control = built.setup, built.setup.controller
    print('simulating')
    motion = simulate.simulate(robot, built.model, built.addresses, setup.start or drawn,
                               setup.duration)
    built.motions['swing'] = motion
    built.results.append(checks.swing(setup, motion, built.matlab))
    if not control or not built.good:
        return
    if built.matlab.controlled is None:
        built.results.append(checks.Check('Motion: with the controller', [], 'MATLAB was not run, '
                                          'and the controller is MATLAB code'))
        return
    print('simulating with the controller running in MATLAB')
    with matlab.LiveController(setup) as live:
        motion = simulate.simulate(robot, built.model, built.addresses, control.start or drawn,
                                   control.duration, live, control.sample_time)
    built.motions['controlled'] = motion
    built.results.append(checks.controlled(setup, motion, built.matlab))


def _warnings(setup, cad, folder, robot, motions, mode):
    out, assembly = [], setup.assembly
    if cad.get('unsaved'):
        out.append(f'{assembly.name} was open with unsaved changes; they are included')
    if assembly.is_file() and hashlib.sha256(assembly.read_bytes()).hexdigest() != cad['sha256']:
        out.append(f'{assembly.name} has changed since it was read; run again without --no-cad')
    for name, c in cad['components'].items():
        if c['mesh']:
            volume = mass_properties(read_stl(folder / c['mesh']))[0]
            if abs(volume - c['volume']) > 0.02 * c['volume']:
                out.append(f'{name}: the mesh has {volume / c["volume"]:.0%} of the volume of the '
                           'part (display only; mass and inertia come from SolidWorks)')
    for i, (joint, found) in enumerate(zip(setup.joints, robot.joints)):
        if joint.limits:
            out += [f'{joint.name} leaves its limits in the motion "{name}"; the limits are in the '
                    'model, but this simulation ignores them, as your equations do'
                    for name, motion in motions.items()
                    if motion.q[:, i].min() < joint.limits[0] or motion.q[:, i].max() > joint.limits[1]]
        elif mode == 'urdf' and found.type == 'slide':
            out.append(f'{joint.name} slides and has no limits; a URDF needs some, so it has '
                       f'+-{urdf.UNLIMITED:g} m. Better: limits = [lower, upper] in its [[joint]]')
    if setup.matlab is None:
        out.append('no [matlab] section: nothing to compare the model with')
    return out
