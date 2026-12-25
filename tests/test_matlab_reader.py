"""The built-in reader for parameter files, used when MATLAB is not there."""
import numpy as np
import pytest

from sw2mujoco import matlab, project
from sw2mujoco.errors import ModelError


@pytest.mark.parametrize('text, value', [
    ('1/12*m*(L^2 + w^2)', 5 / 12 * (0.25 + 0.04)),
    ('-2^2', -4), ('2^-1', .5), ('1.5e-3', .0015), ('.5', .5), ('sqrt(4)*pi', 2 * np.pi),
    ('B(1,2)', 2), ('B(2,1)', 3), ('B(2)', 3), ('v(3)', 9),
    ('[1 2; 3 4]', [[1, 2], [3, 4]]), ('[1, -2]', [[1, -2]]), ('[1 -2]', [[1, -2]]),
    ('[1 - 2]', [[-1]]), ('[m*2 L]', [[10, .5]]),
])
def test_values(text, value):
    known = dict(pi=np.pi, m=5.0, L=.5, w=.2, B=np.array([[1., 2], [3, 4]]), v=np.array([[7., 8, 9]]))
    np.testing.assert_allclose(matlab.evaluate(text, known), value)


@pytest.mark.parametrize('text', ['__import__("os")', 'x.y', 'B(9,9)', 'unknown', '2^3^2', "'text'"])
def test_refused(text):
    with pytest.raises(ModelError):
        matlab.evaluate(text, dict(B=np.eye(2)))


def read(example, script, **settings):
    folder = example('two_link_arm')
    (folder / 'matlab/arm_parameters.m').write_text(script, encoding='utf-8')
    setup = project.load(folder / 'project.toml')
    setup.compare, setup.gravity = {'upper_arm.mass': 'm1'}, 'g'
    for j in setup.joints:
        j.damping = '0'
    for key, value in settings.items():
        setattr(setup, key, value)
    return matlab.read_parameters(setup)


def test_script(example):
    result = read(example, 'clear all; close all\nclc\nglobal m1\nm1 = 2; g = ... gravity\n 9.81; % comment\n'
                           'm1 = m1*2 % shown\npd_tester\nm1 = 100;', stop_before='pd_tester')
    assert (result.number('m1'), result.number('g')) == (4, 9.81)


@pytest.mark.parametrize('line', ['if true\nm1 = 3;\nend', 'm1(1) = 3;', '[m1, x] = deal(3, 4);',
                                  'gravity_vector'])
def test_script_that_needs_matlab_is_refused(example, line):
    """Never go on with a value that a skipped line may have changed."""
    with pytest.raises(ModelError, match='needs MATLAB'):
        read(example, f'g = 9.81;\nm1 = 2;\n{line}\n')


def test_value_that_cannot_be_read_is_refused(example):
    with pytest.raises(ModelError, match='m1'):
        read(example, 'g = 9.81; m1 = 2; m1 = fzero(@cos, 1);')


def test_missing_stop_line(example):
    with pytest.raises(ModelError, match='pd_tester'):
        read(example, 'm1 = 1; g = 9.81;', stop_before='pd_tester')
