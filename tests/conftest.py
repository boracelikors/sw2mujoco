import shutil
from pathlib import Path

import pytest

EXAMPLES = Path(__file__).parent.parent / 'examples'


@pytest.fixture
def example(tmp_path):
    """Copy an example with its saved drawing, optionally with text replaced in its files."""
    def copy(name, replace=()):
        folder = tmp_path / name
        source = EXAMPLES / name
        (folder / 'sw2mujoco_out').mkdir(parents=True)
        shutil.copytree(source / 'matlab', folder / 'matlab')
        shutil.copytree(source / 'sw2mujoco_out/meshes', folder / 'sw2mujoco_out/meshes')
        for path in ('project.toml', f'{name}.SLDASM', 'sw2mujoco_out/cad.json'):
            shutil.copyfile(source / path, folder / path)
        for file, old, new in replace:
            path = folder / file
            text = path.read_text(encoding='utf-8')
            assert text.count(old) == 1, f'{old!r} is {text.count(old)} times in {file}'
            path.write_text(text.replace(old, new), encoding='utf-8')
        return folder
    return copy
