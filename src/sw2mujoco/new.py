"""Write a first project.toml for a drawing.

Links, joints and numbers come from the drawing. A variable of the MATLAB file is filled in if it
is the only one with the right value. Everything else becomes a "?" that has to be answered:
guessing here would hide the mistakes that the checks are there to find.
"""
import json
import os
from pathlib import Path

import numpy as np

from . import matlab
from .errors import ModelError, NeedsMatlab
from .joints import GROUND, find_joints
from .project import JointSetup, Project
from .robot import build_robot

_CLOSE = 1e-3                                # relative, the same as in the checks
_UNITS = {'mass': 'kg', 'length': 'm', 'com': 'm', 'inertia': 'kg m^2'}


def write(path, assembly, cad, drawing, parameters=None, pose_mates=()):
    """Write the project file to `path` and return a message for the user."""
    _, joints = find_joints(cad, pose_mates)
    setup = Project(path, Path(assembly), (0, 1, 0), list(pose_mates), None,
                    [JointSetup(f'q{i + 1}', j.child) for i, j in enumerate(joints)])
    robot = build_robot(cad, drawing, setup)
    variables, stopped = {}, None
    if parameters:
        parameters = Path(parameters)
        if not parameters.is_file():
            raise ModelError(f'MATLAB parameter file not found: {parameters}')
        setup.matlab, setup.parameters = parameters.resolve().parent, parameters.name
        variables, stopped = _variables(setup)
    text = '\n'.join([*_cad(setup, path), *_joints(setup, robot, bool(parameters)),
                      *(_matlab(setup, robot, path, variables, stopped) if parameters else [])]) + '\n'
    path.write_text(text, encoding='utf-8')

    out = ['found in the drawing:']
    out += [f'  {s.name}: {j.type} between {j.parent} and {j.child}, axis '
            f'({", ".join(f"{x:g}" for x in np.round(j.axis, 6) + 0.0)})'
            for s, j in zip(setup.joints, robot.joints)]
    out += [f'  {n}: {", ".join(link.components)}, {link.mass:.4g} kg'
            for n, link in robot.links.items() if n != GROUND]
    out += [f'written: {path}', 'Check "up" in it: the drawing does not say which axis points up.']
    open_questions = text.count('"?"')
    if open_questions:
        out.append(f'Then answer the {open_questions} "?" in it.')
    return '\n'.join([*out, 'After that:  sw2mujoco urdf  or  sw2mujoco mujoco'])


def _variables(setup):
    """The single numbers in the parameter file, and the line where the built-in reader had to
    stop: often the place where the file starts a simulation."""
    variables, stopped = {}, None
    try:
        matlab.read_variables(setup, variables, {})
    except NeedsMatlab as e:
        stopped = e.line                     # what came before that line is still useful
    return {n: float(np.ravel(v)[0]) for n, v in variables.items() if np.size(v) == 1}, stopped


def _cad(setup, path):
    return ['[cad]', f'assembly = {_text(_relative(setup.assembly, path))}',
            _line('up = "y"', 'axis of the drawing that points up: x, y or z'),
            f'pose_mates = {_text(setup.pose_mates)}',
            _line('# tip = "part_name"', 'part whose origin is the tool tip')]


def _joints(setup, robot, has_matlab):
    out = ['']
    for s, j in zip(setup.joints, robot.joints):
        out += ['[[joint]]', f'name = "{s.name}"',
                _line(f'link = {_text(s.link)}', f'{j.type} between {j.parent} and {j.child}'),
                _line(f'damping = "{"?" if has_matlab else "0"}"',
                      'viscous friction: a name from your MATLAB file, or "0"'),
                _line('# drawn_at = "0"', 'value of the joint in the drawing'),
                _line('# limits = [-1, 1]', 'rad' if j.type == 'hinge' else 'm'), '']
    return out


def _matlab(setup, robot, path, variables, stopped):
    folder = _relative(setup.matlab, path)
    gravity = _names(9.81, variables)
    out = ['[matlab]', f'folder = {_text(folder)}', f'parameters = {_text(setup.parameters)}',
           *([_line(f'# stop_before = {_text(stopped.rstrip(";, "))}',
                    'remove the first # if your file starts a simulation here')] if stopped else []),
           f'gravity = {_text(gravity[0] if len(gravity) == 1 else "9.81")}', '',
           _line('[matlab.compare]', 'in the drawing = in your MATLAB file')]
    for s, j in zip(setup.joints, robot.joints):
        for what in ('mass', 'length', 'com', 'inertia') if j.type == 'hinge' else ('mass',):
            try:
                value = robot.quantity(s.link, what)
            except ModelError:               # no clear length
                continue
            if what in ('length', 'com') and value < 1e-9:
                continue
            names = _names(value, variables)
            line = f'{_text(f"{s.link}.{what}")} = {_text(names[0] if len(names) == 1 else "?")}'
            note = f'{value:.6g} {_UNITS[what]} in the drawing'
            if len(names) != 1:
                note += '; ' + (f'it could be {" or ".join(names)}' if names else
                                'no variable has this value')
            out.append(_line(line, note))
    return out + ['', "# Your equations: D(q) q'' + C(q, q') q' + g(q) + friction = 0",
                  '# Remove the # and write your own functions to have them checked.',
                  '# [matlab.equations]', '# inertia = "inertia_matrix(q)"',
                  '# coriolis = "coriolis_matrix(q, qd) * qd"', '# gravity = "gravity_vector(q)"', '',
                  '# [matlab.controller]', '# torque = "my_controller(t, q, qd)"', '',
                  '[simulation]', _line(f'start = {[0] * len(setup.joints)}', 'rad or m'),
                  _line('duration = 5', 's')]


def _line(setting, comment):
    return f'{setting:<33} # {comment}'


def _names(value, variables):
    return [n for n, v in variables.items() if n != 'pi' and abs(v - value) <= _CLOSE * abs(value)]


def _relative(target, path):
    target = Path(target).resolve()
    try:
        return Path(os.path.relpath(target, path.parent)).as_posix()
    except ValueError:                       # on another drive
        return target.as_posix()


def _text(value):
    return json.dumps(value, ensure_ascii=False)
