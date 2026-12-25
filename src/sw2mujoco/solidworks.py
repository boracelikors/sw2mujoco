"""Read an assembly from a running SolidWorks: parts, mass properties, mates and meshes.

The assembly is only read. If it was not open yet, it is opened read-only and closed again.
Everything is in SI units and in the assembly's own coordinate frame.
"""
import hashlib
import json
import re
import winreg
from pathlib import Path

import numpy as np
import pythoncom
from win32com.client import VARIANT, gencache

from .errors import ModelError
from .mesh import write_stl

ASSEMBLY = 2                                 # swDocumentTypes_e.swDocASSEMBLY
SILENT, READ_ONLY = 1, 2                     # swOpenDocOptions_e
SUPPRESSED = 0                               # swComponentSuppressionState_e
MATE_TYPES = {0: 'coincident', 1: 'concentric', 2: 'perpendicular', 3: 'parallel', 4: 'tangent',
              5: 'distance', 6: 'angle', 8: 'symmetric', 9: 'cam', 10: 'gear', 11: 'width',
              13: 'rack and pinion', 15: 'path', 16: 'lock', 17: 'screw', 18: 'linear coupler',
              19: 'universal joint', 20: 'coordinate', 21: 'slot', 22: 'hinge', 23: 'slider',
              24: 'profile center', 25: 'magnetic'}
# swMateEntity2ReferenceType_e
ENTITY_KINDS = {0: 'point', 1: 'line', 2: 'circle', 3: 'plane', 4: 'cylinder', 5: 'sphere'}


class _SolidWorks:
    """Typed access to the SolidWorks API: sw.cast('IFeature', obj)."""

    def __init__(self):
        try:
            clsid = winreg.QueryValue(winreg.HKEY_CLASSES_ROOT, r'SldWorks.Application\CLSID')
            exe = winreg.QueryValue(winreg.HKEY_CLASSES_ROOT, rf'CLSID\{clsid}\LocalServer32')
        except OSError:
            raise ModelError('SolidWorks is not installed on this computer') from None
        try:
            running = pythoncom.GetActiveObject('SldWorks.Application')
        except pythoncom.com_error:
            raise ModelError('SolidWorks is not running: open it first') from None
        guid, lcid, _, major, minor, _ = pythoncom.LoadTypeLib(
            str(Path(exe.strip('"')).parent / 'sldworks.tlb')).GetLibAttr()
        self._types = gencache.EnsureModule(str(guid), lcid, major, minor)
        self.app = self.cast('ISldWorks', running)

    def cast(self, interface, obj):
        cls = getattr(self._types, interface)
        obj = getattr(obj, '_oleobj_', obj)
        return cls(obj.QueryInterface(cls.CLSID, pythoncom.IID_IDispatch))


def read_assembly(path, out_dir):
    """Read `path` (.SLDASM); write cad.json and one STL per part into out_dir; return the data."""
    path, out_dir = Path(path).resolve(), Path(out_dir)
    if not path.is_file():
        raise ModelError(f'assembly not found: {path}')
    sw = _SolidWorks()
    before = sw.app.ActiveDoc
    doc = sw.app.GetOpenDocumentByName(str(path))
    opened_here = doc is None
    if opened_here:
        doc, error, _ = sw.app.OpenDoc6(str(path), ASSEMBLY, SILENT | READ_ONLY, '', 0, 0)
        if doc is None:
            hint = ' (another open document has the same name)' if error & 65536 else ''
            raise ModelError(f'SolidWorks could not open {path.name}, error {error}{hint}')
    doc = sw.cast('IModelDoc2', doc)
    try:
        cad = _read(sw, doc, out_dir)
        cad['unsaved'] = bool(not opened_here and doc.GetSaveFlag())
    finally:
        if opened_here:
            sw.app.CloseDoc(doc.GetPathName())
            if before is not None:
                sw.app.ActivateDoc3(sw.cast('IModelDoc2', before).GetTitle(), False, 0, 0)
    cad['assembly'] = path.name
    cad['sha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
    (out_dir / 'cad.json').write_text(json.dumps(cad, indent=1), encoding='utf-8')
    return cad


def _read(sw, doc, out_dir):
    if doc.GetType() != ASSEMBLY:
        raise ModelError(f'{doc.GetTitle()} is not an assembly')
    asm = sw.cast('IAssemblyDoc', doc)
    asm.ResolveAllLightWeightComponents(False)
    everything = [sw.cast('IComponent2', c) for c in asm.GetComponents(False) or ()]
    top = [c for c in everything if '/' not in c.Name2
           and c.GetSuppression2() != SUPPRESSED and not c.IsEnvelope()]
    if not top:
        raise ModelError('the assembly has no components')
    names = short_names([c.Name2 for c in top])
    top.sort(key=lambda c: names[c.Name2])   # SolidWorks returns them in changing order

    mesh_dir = out_dir / 'meshes'
    mesh_dir.mkdir(parents=True, exist_ok=True)
    for old in mesh_dir.glob('*.stl'):
        old.unlink()
    components = {}
    for c in top:
        if c.Solving == 1:                   # swComponentFlexibleSolving
            raise ModelError(f'{c.Name2} is a flexible subassembly; make it rigid or dissolve it')
        name = names[c.Name2]
        rotation, origin = _transform(c)
        mass, com, inertia, volume = _mass_properties(sw, doc, c)
        leaves = [x for x in everything if x.Name2 == c.Name2 or x.Name2.startswith(c.Name2 + '/')]
        triangles = _triangles(sw, leaves, rotation, origin)
        mesh = None
        if len(triangles):
            mesh = f'meshes/{re.sub(r"[^A-Za-z0-9_-]+", "_", name)}.stl'
            write_stl(out_dir / mesh, triangles)
        components[name] = dict(fixed=bool(c.IsFixed()), rotation=rotation.tolist(),
                                origin=origin.tolist(), mass=mass, com=com.tolist(),
                                inertia=inertia.tolist(), volume=volume, mesh=mesh)
    return dict(components=components, mates=_mates(sw, doc, names))


def short_names(full):
    """'arm^robot-1' -> 'arm'; the instance number stays only where a part is used twice."""
    clean = {f: re.sub(r'\^.*(-\d+)$', r'\1', f) for f in full}
    base = {f: re.sub(r'-\d+$', '', n) for f, n in clean.items()}
    used = list(base.values())
    return {f: base[f] if used.count(base[f]) == 1 else clean[f] for f in full}


def _transform(component):
    """Rotation matrix and origin of a component in the assembly."""
    t = component.Transform2
    data = np.array(getattr(t, 'ArrayData') if t is not None else np.eye(4)[:3].ravel())
    if len(data) < 13:
        raise ModelError(f'{component.Name2}: no position')
    return data[:9].reshape(3, 3).T, data[9:12]


def _mass_properties(sw, doc, component):
    """Mass, centre of mass, inertia tensor about it, volume: as SolidWorks reports them."""
    mp = sw.cast('IMassProperty2', sw.cast('IModelDocExtension', doc.Extension).CreateMassProperty2())
    mp.UseSystemUnits = True
    mp.SelectedItems = VARIANT(pythoncom.VT_ARRAY | pythoncom.VT_DISPATCH, [component._oleobj_])
    if not mp.Recalculate():
        raise ModelError(f'SolidWorks has no mass properties for {component.Name2}')
    if mp.Mass <= 0:                         # e.g. mass overridden with zero: drawn only
        return 0.0, np.zeros(3), np.zeros((3, 3)), mp.Volume
    # Built from the principal axes: GetMomentOfInertia returns the products of inertia with the
    # opposite sign (+integral of xy), which would only show up on parts drawn at an angle.
    axes = np.array([mp.PrincipalAxesOfInertia(i) for i in range(3)])
    inertia = axes.T @ np.diag(mp.PrincipalMomentsOfInertia) @ axes
    diagonal = np.diag(np.array(mp.GetMomentOfInertia(0)).reshape(3, 3))      # 0: about the com
    if np.abs(np.diag(inertia) - diagonal).max() > 1e-5 * diagonal.max():
        raise ModelError(f'{component.Name2}: SolidWorks reports two different inertia tensors')
    return mp.Mass, np.array(mp.CenterOfMass), inertia, mp.Volume


def _triangles(sw, leaves, rotation, origin):
    """Surface triangles (n x 3 x 3) of the component's solid bodies, in the component's frame."""
    found = [np.empty((0, 3, 3))]
    for leaf in leaves:
        if leaf.GetSuppression2() == SUPPRESSED:
            continue
        bodies = leaf.GetBodies3(0, pythoncom.Missing)               # 0: solid bodies
        bodies = bodies[0] if isinstance(bodies, tuple) and len(bodies) == 2 \
            and not hasattr(bodies[0], '_oleobj_') else bodies
        leaf_rotation, leaf_origin = _transform(leaf)
        for body in bodies or ():
            for face in sw.cast('IBody2', body).GetFaces() or ():
                flat = sw.cast('IFace2', face).GetTessTriangles(True)
                if flat:
                    points = np.array(flat).reshape(-1, 3) @ leaf_rotation.T + leaf_origin
                    found.append(((points - origin) @ rotation).reshape(-1, 3, 3))
    return np.concatenate(found)


def _mates(sw, doc, names):
    mates = []
    feature = doc.FirstFeature()
    while feature is not None:
        feature = sw.cast('IFeature', feature)
        if feature.GetTypeName2() == 'MateGroup':
            sub = feature.GetFirstSubFeature()
            while sub is not None:
                sub = sw.cast('IFeature', sub)
                if sub.GetTypeName2().startswith('Mate') and not sub.IsSuppressed():
                    mates.append(_mate(sw, sub, names))
                sub = sub.GetNextSubFeature()
        feature = feature.GetNextFeature()
    return [m for m in mates if m]


def _mate(sw, feature, names):
    specific = feature.GetSpecificFeature2()
    if specific is None:
        return None
    mate = sw.cast('IMate2', specific)
    entities = []
    for i in range(mate.GetMateEntityCount()):
        entity = sw.cast('IMateEntity2', mate.MateEntity(i))
        component = entity.ReferenceComponent
        name = sw.cast('IComponent2', component).Name2.split('/')[0] if component else None
        p = entity.EntityParams
        entities.append(dict(component=names.get(name),              # None: the assembly itself
                             kind=ENTITY_KINDS.get(entity.ReferenceType, 'other'),
                             point=list(p[:3]), direction=list(p[3:6])))
    return dict(name=feature.Name, type=MATE_TYPES.get(mate.Type, f'type {mate.Type}'),
                limits=bool(mate.MaximumVariation or mate.MinimumVariation),
                entities=entities)
