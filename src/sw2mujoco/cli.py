"""Command line: sw2mujoco inspect | run | view."""
import argparse
import hashlib
import json
import sys
import tempfile
from pathlib import Path

import numpy as np

from . import checks, matlab, model, project, report, simulate
from .errors import ModelError
from .joints import GROUND, find_joints
from .mesh import mass_properties, read_stl


def main(argv=None):
    parser = argparse.ArgumentParser(prog='sw2mujoco', description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    p = commands.add_parser('inspect', help='show the links and joints of an assembly')
    p.add_argument('assembly', type=Path)
    p.add_argument('--pose-mate', action='append', default=[], metavar='NAME',
                   help='mate that only holds the drawn pose (can be repeated)')
    p = commands.add_parser('run', help='build the MuJoCo model, compare it with MATLAB, simulate')
    p.add_argument('project', type=Path, help='project file (.toml)')
    p.add_argument('--out', type=Path, help='output folder (default: sw2mujoco_out next to it)')
    p.add_argument('--no-cad', action='store_true',
                   help='use the last reading of the drawing instead of SolidWorks')
    p.add_argument('--no-matlab', action='store_true', help='do not start MATLAB')
    p.add_argument('--no-video', action='store_true')
    p = commands.add_parser('view', help='open a built model in the MuJoCo viewer')
    p.add_argument('model', type=Path, help='robot.xml')
    args = parser.parse_args(argv)
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(encoding='utf-8')
    try:
        return {'inspect': _inspect, 'run': _run, 'view': _view}[args.command](args)
    except ModelError as e:
        print(f'error: {e}', file=sys.stderr)
        return 2


def _read_drawing(path, out):
    if sys.platform != 'win32':
        raise ModelError('reading a drawing needs Windows and SolidWorks; use --no-cad with a '
                         'saved reading')
    from .solidworks import read_assembly
    return read_assembly(path, out)


def _inspect(args):
    with tempfile.TemporaryDirectory() as out:
        cad = _read_drawing(args.assembly, out)
    print('parts:')
    for name, c in cad['components'].items():
        print(f'  {name:<24} {c["mass"]:>10.4g} kg{"   fixed" if c["fixed"] else ""}')
    print('mates: ' + ', '.join(m['name'] for m in cad['mates']))
    links, joints = find_joints(cad, args.pose_mate)
    print('links:')
    for name, parts in links.items():
        print(f'  {name:<24} {", ".join(parts) or "-"}')
    print('joints:')
    for j in joints:
        print(f'  {j.type} {j.parent} -> {j.child}, axis {np.round(j.axis, 6).tolist()} '
              f'through {np.round(j.point, 6).tolist()} m')
    return 0


def _run(args):
    setup = project.load(args.project)
    out = (args.out or setup.path.parent / 'sw2mujoco_out').resolve()
    out.mkdir(parents=True, exist_ok=True)
    for old in ('robot.xml', 'report.md', *(f'{motion}.{kind}' for motion in ('swing', 'controlled')
                                            for kind in ('csv', 'png', 'mp4'))):
        (out / old).unlink(missing_ok=True)  # never leave results of an earlier model behind

    if args.no_cad:
        saved = out / 'cad.json'
        if not saved.is_file():
            raise ModelError(f'{saved} not found: run once with SolidWorks first')
        cad = json.loads(saved.read_text(encoding='utf-8'))
        if cad['assembly'] != setup.assembly.name:
            raise ModelError(f'{saved} was read from {cad["assembly"]}')
    else:
        print(f'reading {setup.assembly.name} from SolidWorks')
        cad = _read_drawing(setup.assembly, out)
    robot = model.build_robot(cad, out, setup)

    q, qd = checks.random_poses(setup)
    constants = {}
    for e in setup.expressions:
        try:
            constants[e] = np.array([[float(e)]])
        except ValueError:
            pass
    if setup.matlab is None:
        if len(constants) < len(setup.expressions):
            raise ModelError('without a [matlab] section, gravity and damping must be numbers')
        result = None
    elif matlab.available() and not args.no_matlab:
        print('running the MATLAB files')
        result = matlab.run(setup, q, qd)
    else:
        result = matlab.read_parameters(setup)

    def number(expression):
        return result.number(expression) if result else float(constants[expression][0, 0])

    path = model.write_mjcf(robot, setup, number, out)
    good = False
    try:
        compiled, addresses = model.load_mjcf(path, robot)
        results = []
        if result:
            results = [checks.parameters(robot, setup, result),
                       checks.equations(robot, setup, compiled, addresses, result, q, qd)]
        motions = {}
        if _good(results):
            drawn = [number(j.drawn_at) for j in setup.joints]
            for name, check, motion in _motions(robot, setup, compiled, addresses, result, drawn):
                results.append(check)
                motions[name] = motion
                if not _good(results):
                    break
        good = _good(results)
    finally:
        if not good:
            path.unlink()                    # a robot.xml that exists has passed its checks

    warnings = _warnings(cad, out, setup.assembly)
    if setup.matlab is None:
        warnings.append('no [matlab] section: nothing to compare the model with')
    (out / 'report.md').write_text(report.markdown(setup, robot, result, results, warnings),
                                   encoding='utf-8')
    print(report.console(results, warnings))
    if not good:
        print(f'No model written: fix the lines marked WRONG first. Details: {out / "report.md"}')
        return 1
    for name, motion in motions.items():
        if motion is None:
            continue
        simulate.save_csv(out / f'{name}.csv', setup, motion)
        curves = (result.controlled, result.torque) if name == 'controlled' else (
            result and result.swing, None)
        simulate.plot(out / f'{name}.png', setup, motion, *curves)
        if not args.no_video:
            simulate.video(out / f'{name}.mp4', compiled, addresses, motion)
    print(f'results in {out}')
    return 0


def _good(results):
    return all(c.ok or c.skipped for c in results)


def _motions(robot, setup, compiled, addresses, result, drawn):
    """Simulate the free swing, then the motion with the controller; compare each with MATLAB."""
    print('simulating')
    swing = simulate.simulate(robot, compiled, addresses, setup.start or drawn, setup.duration)
    yield 'swing', checks.swing(setup, swing, result), swing
    control = setup.controller
    if control and result.controlled is None:
        yield 'controlled', checks.Check('Motion: with the controller', [], 'MATLAB was not run, '
                                         'and the controller is MATLAB code'), None
    elif control:
        print('simulating with the controller running in MATLAB')
        with matlab.LiveController(setup) as live:
            motion = simulate.simulate(robot, compiled, addresses, control.start or drawn,
                                       control.duration, live, control.sample_time)
        yield 'controlled', checks.controlled(setup, motion, result), motion


def _warnings(cad, folder, assembly):
    out = []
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
    return out


def _view(args):
    import mujoco
    import mujoco.viewer

    if not args.model.is_file():
        raise ModelError(f'{args.model} not found')
    mujoco.viewer.launch(mujoco.MjModel.from_xml_path(str(args.model)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
