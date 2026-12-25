import json
import shutil
from pathlib import Path

import pytest

from sw2mujoco import matlab, mjcf, project, simulate
from sw2mujoco.robot import build_robot

EXAMPLES = Path(__file__).parent.parent / 'examples'
DRAWING = 'sw2mujoco_out/drawing'


def build(folder, write=mjcf.write):
    """Write and load a model with the parameters that the built-in reader finds."""
    setup = project.load(folder / 'project.toml')
    cad = json.loads((folder / DRAWING / 'cad.json').read_text(encoding='utf-8'))
    robot = build_robot(cad, folder / DRAWING, setup)
    values = matlab.read_parameters(setup)
    path = write(robot, setup, values.number, folder / 'model')
    return setup, robot, values, *simulate.load(path, robot, setup.controller)


@pytest.fixture
def example(tmp_path):
    """Copy an example with its saved drawing, optionally with text replaced in its files."""
    def copy(name, replace=()):
        folder = tmp_path / name
        source = EXAMPLES / name
        shutil.copytree(source / 'matlab', folder / 'matlab')
        shutil.copytree(source / DRAWING, folder / DRAWING)
        for path in ('project.toml', f'{name}.SLDASM'):
            shutil.copyfile(source / path, folder / path)
        for file, old, new in replace:
            path = folder / file
            text = path.read_text(encoding='utf-8')
            assert text.count(old) == 1, f'{old!r} is {text.count(old)} times in {file}'
            path.write_text(text.replace(old, new), encoding='utf-8')
        return folder
    return copy
