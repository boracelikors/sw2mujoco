"""The result as text: on the screen and in report.md."""
import numpy as np

from .joints import GROUND


def verdict(checks):
    failed = [c for c in checks if not c.ok and not c.skipped]
    if failed:
        return 'FAILED'
    return 'PASSED, but not everything was checked' if any(c.skipped for c in checks) else 'PASSED'


def markdown(built, robot, warnings):
    project, matlab, checks = built.setup, built.matlab, built.results
    out = [f'# {project.assembly.name}: {verdict(checks)}', '', f'Checked file: {built.path.name}. ']
    if matlab is not None:
        source = f'MATLAB {matlab.version}' if matlab.version else matlab.source
        out[-1] += (f'MATLAB files evaluated with: {source}. '
                    f'Relative tolerance: {project.tolerance:g}.')
    out += ['']
    out += [f'- **Warning:** {w}' for w in warnings] + ([''] if warnings else [])
    out += ['## Found in the drawing', '', '| Joint | Type | Between | Axis | From the mates |',
            '|---|---|---|---|---|']
    for name, j in zip(robot.names, robot.joints):
        axis = ', '.join(f'{x:g}' for x in np.round(j.axis, 6) + 0.0)
        out.append(f'| {name} | {j.type} | {j.parent} → {j.child} | ({axis}) | {", ".join(j.mates)} |')
    out += ['', '| Link | Mass (kg) | Parts |', '|---|---|---|']
    out += [f'| {n} | {link.mass:.6g} | {", ".join(link.components) or "–"} |'
            for n, link in robot.links.items() if n != GROUND]
    for check in checks:
        out += ['', f'## {check.title}', '']
        if check.skipped:
            out.append(f'**Not checked:** {check.skipped}.')
            continue
        first = 'Relative error' if not check.title.startswith('Motion') else 'Error'
        head = 'Drawing' if check.title.startswith('Parameters') else 'MuJoCo'
        out += [f'| | Result | MATLAB | {head} | {first} | |', '|---|---|---|---|---|---|']
        out += [f'| {r.name} | {"ok" if r.ok else "**WRONG**"} | {r.matlab:.6g} | {r.cad:.6g} | '
                f'{r.error:.1e} | {r.note} |' for r in check.rows]
    return '\n'.join(out) + '\n'


def console(checks, warnings):
    out = [f'warning: {w}' for w in warnings]
    for check in checks:
        out.append(f'\n{check.title}')
        if check.skipped:
            out.append(f'  not checked: {check.skipped}')
        for r in check.rows:
            mark = 'ok   ' if r.ok else 'WRONG'
            name = r.name if len(r.name) <= 42 else r.name.split(' = ')[0]
            out.append(f'  {mark} {name:<42} {r.matlab:>12.6g} {r.cad:>12.6g}   '
                       f'error {r.error:.1e}' + ('' if r.ok else f'   {r.note}'))
    return '\n'.join([*out, '', verdict(checks)])
