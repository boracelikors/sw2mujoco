"""Triangle meshes: binary STL files, volume and size."""
import numpy as np

_RECORD = np.dtype([('normal', '<f4', 3), ('points', '<f4', (3, 3)), ('attribute', '<u2')])


def write_stl(path, triangles):
    triangles = np.asarray(triangles, float)
    normal = np.cross(triangles[:, 1] - triangles[:, 0], triangles[:, 2] - triangles[:, 0])
    length = np.linalg.norm(normal, axis=1, keepdims=True)
    data = np.zeros(len(triangles), _RECORD)
    data['normal'] = np.divide(normal, length, out=np.zeros_like(normal), where=length > 0)
    data['points'] = triangles
    with open(path, 'wb') as f:
        f.write(b'sw2mujoco'.ljust(80, b'\0'))
        f.write(np.uint32(len(triangles)).tobytes())
        f.write(data.tobytes())


def read_stl(path):
    with open(path, 'rb') as f:
        f.seek(80)
        count = int(np.frombuffer(f.read(4), '<u4')[0])
        return np.frombuffer(f.read(), _RECORD, count)['points'].astype(float)


def mass_properties(triangles):
    """Volume, centroid and second-moment inertia (density 1) of a closed mesh."""
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    det = np.einsum('ij,ij->i', a, np.cross(b, c))                   # 6 x signed tetrahedron volume
    volume = det.sum() / 6
    centroid = (det[:, None] * (a + b + c)).sum(0) / 24 / volume
    s = a + b + c
    products = sum(np.einsum('i,ij,ik->jk', det, p, p) for p in (a, b, c, s)) / 120
    products -= volume * np.outer(centroid, centroid)
    return volume, centroid, np.trace(products) * np.eye(3) - products
