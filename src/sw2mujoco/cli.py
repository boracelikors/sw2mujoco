"""SolidWorks and MATLAB in, URDF or MuJoCo simulation out."""
import argparse
import sys
from pathlib import Path

from . import mjcf, new, simulate, urdf
from .errors import ModelError
from .pipeline import build, read_drawing, results_folder


def main(argv=None):
    parser = argparse.ArgumentParser(prog='sw2mujoco', description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True, metavar='command')

    p = commands.add_parser('new', help='look at a drawing and write a project.toml for it')
    p.add_argument('assembly', type=Path, help='SolidWorks assembly (.SLDASM)')
    p.add_argument('parameters', type=Path, nargs='?', help='MATLAB file with your parameters (.m)')
    p.add_argument('--pose-mate', action='append', default=[], metavar='NAME',
                   help='mate that only holds the drawn pose (can be repeated)')
    p.set_defaults(action=_new)

    model = argparse.ArgumentParser(add_help=False)
    model.add_argument('project', type=Path, nargs='?', default=Path('project.toml'),
                       help='project file or its folder (default: project.toml here)')
    model.add_argument('--no-cad', action='store_true',
                       help='use the last reading of the drawing instead of SolidWorks')
    model.add_argument('--no-matlab', action='store_true', help='do not start MATLAB')
    p = commands.add_parser('urdf', parents=[model], help='check everything and write a URDF')
    p.add_argument('--package', metavar='NAME', help='ROS package that the meshes will be in')
    p.add_argument('--collision', action='store_true', help='also use the meshes for collisions')
    p.set_defaults(action=_urdf)
    p = commands.add_parser('mujoco', parents=[model],
                            help='check everything, write a MuJoCo model and simulate it')
    p.add_argument('--no-video', action='store_true')
    p.set_defaults(action=_mujoco)

    p = commands.add_parser('view', help='open the result in the MuJoCo viewer')
    p.add_argument('model', type=Path, nargs='?', default=Path('.'),
                   help='robot.xml, robot.urdf or the project folder (default: here)')
    p.set_defaults(action=_view)

    args = parser.parse_args(argv)
    if hasattr(sys.stdout, 'reconfigure'):
        sys.stdout.reconfigure(encoding='utf-8')
    try:
        return args.action(args)
    except ModelError as e:
        print(f'error: {e}', file=sys.stderr)
        return 2


def _new(args):
    path = Path('project.toml').resolve()
    if path.exists():
        raise ModelError(f'{path} already exists')
    folder = results_folder(path) / 'drawing'
    cad = read_drawing(args.assembly, folder)
    print(new.write(path, args.assembly, cad, folder, args.parameters, args.pose_mate))
    return 0


def _urdf(args):
    def write(*robot):
        return urdf.write(*robot, args.package, args.collision)

    built = build(args.project, 'urdf', write, args.no_cad, not args.no_matlab)
    return _finish(built)


def _mujoco(args):
    built = build(args.project, 'mujoco', mjcf.write, args.no_cad, not args.no_matlab)
    for name, motion in built.motions.items():
        theirs = built.matlab.curves(name) if built.matlab else (None, None)
        simulate.save_csv(built.folder / f'{name}.csv', built.setup, motion)
        simulate.plot(built.folder / f'{name}.png', built.setup, motion, *theirs)
        if not args.no_video:
            simulate.video(built.folder / f'{name}.mp4', built.model, built.addresses, motion)
    return _finish(built)


def _view(args):
    import mujoco
    import mujoco.viewer

    path = args.model
    if path.is_dir():
        out = results_folder(path / 'project.toml')
        found = [out / 'mujoco/robot.xml', out / 'urdf/robot.urdf']
        path = next((p for p in found if p.is_file()), found[0])
    if not path.is_file():
        raise ModelError(f'{path} not found; run  sw2mujoco mujoco  first')
    mujoco.viewer.launch(mujoco.MjModel.from_xml_path(str(path)))
    return 0


def _finish(built):
    if built.good:
        print(f'{built.path.name} and everything that belongs to it: {built.folder}')
        return 0
    print(f'No model written: fix the lines marked WRONG first. Details: {built.folder / "report.md"}')
    return 1


if __name__ == '__main__':
    sys.exit(main())
