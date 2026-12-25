"""Find links and joints from the mates of an assembly.

Nothing is guessed from names. Every mate forbids some small motions of one part relative to
another. All mates together are a set of linear equations in the parts' velocities, and what is
left (the null space) is how the assembly can really move. Parts that cannot move relative to
each other are one link; two mated links with exactly one relative motion are a joint, and that
motion is its axis.
"""
from dataclasses import dataclass, field

import numpy as np

from .errors import ModelError

GROUND = 'world'
TOL = 1e-6


@dataclass
class Joint:
    parent: str
    child: str
    type: str                                # 'hinge' or 'slide'
    axis: np.ndarray                         # unit vector, assembly frame
    point: np.ndarray                        # a point on the axis, assembly frame
    mates: list = field(default_factory=list)


def find_joints(cad, pose_mates=()):
    """Return (links, joints): {link: [components]} and the joints from the ground outwards.

    A link is named after its heaviest component. pose_mates only hold the arm in the drawn
    pose; they are left out.
    """
    names = list(cad['components'])
    known = {m['name'] for m in cad['mates']}
    missing = [p for p in pose_mates if p not in known]
    if missing:
        raise ModelError(f'pose_mates not found in the assembly (or already suppressed): '
                         f'{", ".join(missing)}\nmates: {", ".join(sorted(known))}')
    mates = [m for m in cad['mates'] if m['name'] not in pose_mates]
    fixed = {n for n in names if cad['components'][n]['fixed']}
    if not fixed and not any(e['component'] is None for m in mates for e in m['entities']):
        raise ModelError('nothing holds the assembly: fix the base component in SolidWorks')

    motions = _motions(names, fixed, mates)
    if motions.shape[1] == 0:
        raise ModelError('no part can move. List the mates that only hold the drawn pose under '
                         'pose_mates (with "new": --pose-mate NAME), or suppress them. Mates: '
                         + ", ".join(m["name"] for m in mates))

    def relative(a, b):
        zero = np.zeros((6, motions.shape[1]))
        ta = zero if a is None else motions[6 * names.index(a):][:6]
        tb = zero if b is None else motions[6 * names.index(b):][:6]
        return tb - ta

    # parts without relative motion are one link; None stands for the ground
    groups = []
    for n in [None, *names]:
        for g in groups:
            if np.abs(relative(g[0], n)).max() < TOL:
                g.append(n)
                break
        else:
            groups.append([n])
    mass = {n: c['mass'] for n, c in cad['components'].items()}
    title = [GROUND] + [max(g, key=lambda n: mass[n]) for g in groups[1:]]
    group_of = {n: i for i, g in enumerate(groups) for n in g}

    touching = {}
    for m in mates:
        pair = sorted({group_of[e['component']] for e in m['entities']})
        for i, a in enumerate(pair):
            for b in pair[i + 1:]:
                touching.setdefault((a, b), []).append(m['name'])
    edges = {}
    for (a, b), by in touching.items():
        space = _basis(relative(groups[a][0], groups[b][0]))
        if space.shape[1] == 1:
            edges[a, b] = (space[:, 0], by)

    joints, reached, queue = [], {0}, [0]
    while queue:
        a = queue.pop(0)
        for (i, j), (twist, by) in edges.items():
            b = j if i == a else i if j == a else None
            if b is None or b in reached:
                continue
            kind, axis, point = _axis(twist, title[a], title[b])
            joints.append(Joint(title[a], title[b], kind, axis, point, by))
            reached.add(b)
            queue.append(b)
    loose = [title[i] for i in range(len(groups)) if i not in reached]
    if loose:
        raise ModelError(f'{", ".join(loose)}: not attached by a hinge or a slider. Its mates leave '
                         'more than one free motion, so there is no single joint')
    if len(edges) != len(joints) or motions.shape[1] != len(joints):
        raise ModelError('the mates form a closed loop; only open chains and trees are supported')
    return ({title[i]: [n for n in g if n is not None] for i, g in enumerate(groups)}, joints)


def _motions(names, fixed, mates):
    """Basis (6 parts x motions) of the velocities the mates allow. Per part: (v at origin, w)."""
    rows = [np.zeros((0, 6 * len(names)))]
    for n in fixed:
        block = np.zeros((6, 6 * len(names)))
        block[:, 6 * names.index(n):][:, :6] = np.eye(6)
        rows.append(block)
    for m in mates:
        if m['limits'] and m['type'] in ('distance', 'angle'):
            continue                         # a limit mate allows motion inside its range
        for a, b, c in _constraints(m):
            block = np.zeros((len(c), 6 * len(names)))
            if a is not None:
                block[:, 6 * names.index(a):][:, :6] -= c
            if b is not None:
                block[:, 6 * names.index(b):][:, :6] += c
            rows.append(block)
    matrix = np.concatenate(rows)
    if not len(matrix):
        return np.eye(6 * len(names))
    _, s, vt = np.linalg.svd(matrix)
    rank = int((s > TOL * max(1.0, s[0])).sum())
    return vt[rank:].T


def _constraints(mate):
    """[(component a, component b, rows)]: rows @ (relative twist of b to a) = 0."""
    if mate['type'] == 'width' and all(e['kind'] == 'plane' for e in mate['entities']):
        a = mate['entities'][0]              # centred between two faces: keeps its distance to both
        b = next(e for e in mate['entities'] if e['component'] != a['component'])
        pairs = [('distance', a, b)]
    elif len(mate['entities']) == 2:
        pairs = [(mate['type'], *mate['entities'])]
    else:
        raise ModelError(f'mate {mate["name"]} ({mate["type"]}) is not supported')
    out = []
    for kind, a, b in pairs:
        if a['component'] == b['component']:
            continue
        rows = _rows(kind, a, b)
        if rows is None:
            raise ModelError(f'mate {mate["name"]}: {kind} between {a["kind"]} and {b["kind"]} is '
                             'not supported; use coincident, concentric, distance, parallel, '
                             'perpendicular, angle or lock')
        out.append((a['component'], b['component'], np.array(rows).reshape(-1, 6)))
    return out


def _rows(kind, a, b):
    if kind == 'lock':
        return np.eye(6)
    # round faces and edges act through their axis or centre, where the mate type allows that
    both_round = a['kind'] == b['kind'] == 'cylinder'
    axial = {'cylinder': 'line'} if kind != 'coincident' or both_round else {}
    if kind == 'concentric':
        axial.update(circle='line', sphere='point')
    a, b = ({**e, 'kind': axial.get(e['kind'], e['kind'])} for e in (a, b))
    order = {'plane': 0, 'line': 1, 'point': 2}
    if a['kind'] not in order or b['kind'] not in order:
        return None
    if order[a['kind']] > order[b['kind']]:
        a, b = b, a
    pair = a['kind'], b['kind']
    pa, pb = np.array(a['point']), np.array(b['point'])
    da, db = np.array(a['direction']), np.array(b['direction'])

    def turn(u):                             # no rotation about u
        return np.concatenate([np.zeros(3), u])

    def move(p, u):                          # point p does not move along u:  u.(v + w x p) = 0
        return np.concatenate([u, np.cross(p, u)])

    def across(d):                           # two unit vectors perpendicular to d
        e = np.eye(3)[np.argmin(np.abs(d))]
        u = np.cross(d, e)
        u /= np.linalg.norm(u)
        return u, np.cross(d, u)

    together = kind in ('coincident', 'distance') or (kind == 'concentric' and 'plane' not in pair)
    if pair == ('plane', 'plane') or pair == ('line', 'line'):
        if kind in ('perpendicular', 'angle'):
            n = np.cross(da, db)
            return [turn(n / np.linalg.norm(n))] if np.linalg.norm(n) > TOL else None
        rows = [turn(u) for u in across(da)]
        if kind == 'parallel':
            return rows
        if not together:
            return None
        if pair[0] == 'plane':
            return rows + [move(pb, da)]
        offset = pb - pa - (pb - pa) @ da * da
        if kind == 'distance' and np.linalg.norm(offset) > TOL:
            return rows + [move(pb, offset / np.linalg.norm(offset))]
        return rows + [move(pb, u) for u in across(da)]
    if pair == ('plane', 'line'):
        if kind == 'perpendicular':          # the line stays along the plane's normal
            return [turn(u) for u in across(da)]
        if kind not in ('parallel', 'angle') and not together:
            return None
        n = np.cross(da, db)
        if np.linalg.norm(n) < TOL:
            return None
        rows = [turn(n / np.linalg.norm(n))]
        return rows + [move(pb, da)] if together else rows
    if not together:
        return None
    if pair == ('plane', 'point'):
        return [move(pb, da)]
    if pair == ('line', 'point'):
        offset = pb - pa - (pb - pa) @ da * da
        if kind == 'distance' and np.linalg.norm(offset) > TOL:
            return [move(pb, offset / np.linalg.norm(offset))]
        return [move(pb, u) for u in across(da)]
    offset = pb - pa                         # point on point
    if kind == 'distance' and np.linalg.norm(offset) > TOL:
        return [move(pb, offset / np.linalg.norm(offset))]
    return [move(pb, u) for u in np.eye(3)]


def _basis(columns):
    u, s, _ = np.linalg.svd(columns, full_matrices=False)
    return u[:, s > TOL]


def _axis(twist, parent, child):
    v, w = twist[:3], twist[3:]
    if np.linalg.norm(w) < TOL:
        axis, point, kind = v / np.linalg.norm(v), np.zeros(3), 'slide'
    else:
        if abs(v @ w) > TOL * (w @ w):
            raise ModelError(f'{child} moves on a screw relative to {parent}; not supported')
        axis, point, kind = w / np.linalg.norm(w), np.cross(w, v) / (w @ w), 'hinge'
    axis[np.abs(axis) < 1e-9] = 0
    point[np.abs(point) < 1e-12] = 0
    # positive direction: along the positive coordinate axis that dominates it
    return kind, axis * np.sign(axis[np.argmax(np.abs(axis))]) + 0.0, point

