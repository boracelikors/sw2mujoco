"""The project file (.toml): which drawing, which MATLAB files, and how they belong together."""
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

from .errors import ModelError

STEP = 0.001                                 # s, time step of both simulations
EQUATIONS = ('inertia', 'coriolis', 'gravity', 'tip')
QUANTITIES = ('mass', 'com', 'inertia', 'length', 'size_x', 'size_y', 'size_z')
_ALLOWED = {
    'project': {'cad', 'joint', 'matlab', 'simulation', 'checks'},
    'cad': {'assembly', 'up', 'pose_mates', 'tip'},
    'joint': {'name', 'link', 'damping', 'drawn_at', 'axis', 'limits'},
    'matlab': {'folder', 'parameters', 'stop_before', 'gravity', 'compare', 'equations',
               'controller'},
    'equations': {*EQUATIONS, 'tip_axes'},
    'controller': {'torque', 'sample_time', 'start', 'duration'},
    'simulation': {'start', 'duration'},
    'checks': {'tolerance', 'swing_tolerance', 'poses'},
}
_UP = {'x': (1, 0, 0), 'y': (0, 1, 0), 'z': (0, 0, 1)}


@dataclass
class JointSetup:
    name: str
    link: str                                # the link this joint moves
    damping: str = '0'                       # viscous friction, a MATLAB expression
    drawn_at: str = '0'                      # value of the joint in the drawn pose
    axis: str = '+'                          # '-' turns the positive direction round
    limits: list | None = None               # [lower, upper] in rad or m; the checks ignore them


@dataclass
class Controller:
    torque: str                              # MATLAB expression in t, q, qd: one value per joint
    start: list | None
    duration: float
    sample_time: float = STEP                # s, the torque is held in between


@dataclass
class Project:
    path: Path
    assembly: Path
    up: tuple
    pose_mates: list
    tip: str | None
    joints: list
    matlab: Path | None = None               # folder with the .m files
    parameters: str | None = None
    stop_before: str | None = None
    gravity: str = '9.81'
    compare: dict = field(default_factory=dict)      # 'link.quantity' -> MATLAB expression
    equations: dict = field(default_factory=dict)    # name -> MATLAB expression in q, qd
    tip_axes: str = 'xyz'
    controller: Controller | None = None
    start: list | None = None
    duration: float = 5.0
    tolerance: float = 1e-3                  # relative, parameters and equations
    swing_tolerance: float = 1e-3            # rad or m, joint positions during the swing
    poses: int = 50

    @property
    def expressions(self):
        """Every MATLAB expression that is a constant."""
        out = [self.gravity, *self.compare.values()]
        for j in self.joints:
            out += [j.damping, j.drawn_at]
        return list(dict.fromkeys(out))


def load(path):
    path = Path(path).resolve()
    if not path.is_file():
        raise ModelError(f'project file not found: {path}')
    try:
        data = tomllib.loads(path.read_text(encoding='utf-8'))
    except tomllib.TOMLDecodeError as e:
        raise ModelError(f'{path.name}: {e}') from None
    _known(data, 'project')
    cad, matlab = data.get('cad', {}), data.get('matlab', {})
    sim, checks = data.get('simulation', {}), data.get('checks', {})
    equations, control = dict(matlab.get('equations', {})), matlab.get('controller', {})
    for section, name in ((cad, 'cad'), (matlab, 'matlab'), (sim, 'simulation'),
                          (checks, 'checks'), (equations, 'equations'), (control, 'controller')):
        _known(section, name)
    if 'assembly' not in cad:
        raise ModelError('the project file needs  [cad] assembly = "..."')
    joints = []
    for j in data.get('joint', []):
        _known(j, 'joint')
        if 'name' not in j or 'link' not in j:
            raise ModelError('every [[joint]] needs a name and the link it moves')
        limits = j.pop('limits', None)
        if limits is not None and not _is_range(limits):
            raise ModelError(f'joint {j["name"]}: limits must be [lower, upper] in rad or m')
        joints.append(JointSetup(**{k: str(v) for k, v in j.items()}, limits=limits))
        if joints[-1].axis not in ('+', '-'):
            raise ModelError(f'joint {j["name"]}: axis must be "+" or "-"')
    if not joints:
        raise ModelError('the project file needs a [[joint]] for every joint')
    for key in matlab.get('compare', {}):
        if key.rpartition('.')[2] not in QUANTITIES:
            raise ModelError(f'[matlab.compare] "{key}": use link.quantity with one of '
                             f'{", ".join(QUANTITIES)}')
    if equations and not {'inertia', 'coriolis', 'gravity'} <= set(equations):
        raise ModelError('[matlab.equations] needs inertia, coriolis and gravity')
    up = cad.get('up', 'z')
    if up not in _UP:
        raise ModelError('[cad] up must be "x", "y" or "z"')
    if matlab and 'parameters' not in matlab:
        raise ModelError('[matlab] needs  parameters = "file.m"')
    start, duration = sim.get('start'), float(sim.get('duration', 5.0))
    for name, value in (('simulation', start), ('matlab.controller', control.get('start'))):
        if value is not None and len(value) != len(joints):
            raise ModelError(f'[{name}] start needs {len(joints)} values, one per joint')
    if control:
        control = _controller(control, equations, start, duration)
    folder = path.parent
    out = Project(
        path=path, assembly=folder / cad['assembly'], up=_UP[up],
        pose_mates=list(cad.get('pose_mates', [])), tip=cad.get('tip'), joints=joints,
        matlab=(folder / matlab.get('folder', '.')) if matlab else None,
        parameters=matlab.get('parameters'), stop_before=matlab.get('stop_before'),
        gravity=str(matlab.get('gravity', 9.81)),
        compare={k: str(v) for k, v in matlab.get('compare', {}).items()},
        tip_axes=equations.pop('tip_axes', 'xyz'), equations=equations,
        controller=control or None, start=start, duration=duration, **checks)
    missing = [f'damping of {j.name}' for j in joints if j.damping == '?']
    missing += [key for key, expression in out.compare.items() if expression == '?']
    if missing:                              # left there by "sw2mujoco new"
        raise ModelError(f'{path.name} still has a "?" for {", ".join(missing)}: write the name '
                         'from your MATLAB file, or a number')
    return out


def _is_range(limits):
    return (isinstance(limits, list) and len(limits) == 2
            and all(type(x) in (int, float) for x in limits) and limits[0] < limits[1])


def _controller(section, equations, start, duration):
    if 'torque' not in section:
        raise ModelError('[matlab.controller] needs  torque = "my_controller(t, q, qd)"')
    if not equations:
        raise ModelError('[matlab.controller] needs [matlab.equations]: without them there is no '
                         'MATLAB motion to compare with')
    out = Controller(str(section['torque']), section.get('start', start),
                     float(section.get('duration', duration)), float(section.get('sample_time', STEP)))
    steps = out.sample_time / STEP
    if round(steps) < 1 or abs(steps - round(steps)) > 1e-6:
        raise ModelError(f'[matlab.controller] sample_time must be a multiple of {STEP} s')
    return out


def _known(section, name):
    extra = set(section) - _ALLOWED[name]
    if extra:
        raise ModelError(f'unknown setting in the project file: {", ".join(sorted(extra))} '
                         f'({name} knows {", ".join(sorted(_ALLOWED[name]))})')
