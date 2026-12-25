"""Generate reduced collision meshes from the original Pro450 v2 CAD meshes."""

from collections import Counter
from pathlib import Path
import shutil
import struct
import subprocess

import numpy as np


STL_DTYPE = np.dtype([
    ('normal', '<f4', 3), ('vertices', '<f4', (3, 3)), ('attribute', '<u2'),
])

ARM_TARGETS = {'base': 13000, 'link1': 10500, 'link2': 5500, 'link3': 5500,
               'link4': 5500, 'link5': 9000, 'link6': 2700}
ARM_ERROR_LIMITS_M = {'base': 0.0012, 'link1': 0.0006, 'link5': 0.0006}
GRIPPER_ARM_TARGETS = {
    'base': 133500, 'link1': 110000, 'link2': 35000, 'link3': 35000,
    'link4': 30000, 'link5': 30000, 'link6': 10000,
}
BASE_GROUND_BAND_M = 0.003


def read_stl(path):
    data = path.read_bytes()
    count, = struct.unpack_from('<I', data, 80)
    if len(data) != 84 + STL_DTYPE.itemsize * count:
        raise ValueError(f'Expected binary STL: {path}')
    return np.frombuffer(data, dtype=STL_DTYPE, count=count, offset=84)


def reduce_collision_stl(source, destination, link, scale, *, with_gripper):
    original = read_stl(source)
    if link not in ARM_TARGETS:
        shutil.copyfile(source, destination)
        return len(original), len(original), 0.0

    points, inverse = np.unique(original['vertices'].reshape(-1, 3), axis=0,
                                return_inverse=True)
    points_m = (points * scale).astype('<f4')
    faces = inverse.reshape(-1, 3).astype('<u4')
    locks = np.zeros(len(points), dtype=np.uint8)
    # Keep axis extrema, and keep the complete faces of the fixed base's
    # ground band. The base collision mesh is expressed in the base frame.
    for axis in range(3):
        for vertex in (points_m[:, axis].argmin(), points_m[:, axis].argmax()):
            locks[vertex] = 1
    protected_vertices = np.zeros(len(points), dtype=bool)
    if link == 'base':
        z = points_m[:, 2]
        protected_vertices = z <= z.min() + BASE_GROUND_BAND_M
    if link == 'link1' and not with_gripper:
        # The bare-arm CAD has a thin recessed surface around its J1
        # mounting bore. Collapsing it can erase the surface entirely.
        x, y, z = points_m.T
        protected_vertices = ((np.abs(x + 0.01424) <= 0.003)
                              & (np.hypot(y + 0.005, z - 0.01463) < 0.020))
    protected = np.any(protected_vertices[faces], axis=1)
    locks[faces[protected].ravel()] = 1

    # The v1 mesh budgets differ substantially by model. Spend the extra
    # triangles on tighter geometry in the gripper configuration.
    targets = GRIPPER_ARM_TARGETS if with_gripper else ARM_TARGETS
    error_limit = 0.0001 if with_gripper else ARM_ERROR_LIMITS_M.get(link, 0.0012)
    command = ['node', str(Path(__file__).with_name('decimate_v2_mesh.mjs')),
               str(targets[link]), str(error_limit)]
    data = (struct.pack('<II', len(points), faces.size) + points_m.tobytes()
            + faces.tobytes() + locks.tobytes())
    result = subprocess.run(command, input=data, capture_output=True, check=False)
    if result.returncode:
        raise RuntimeError(result.stderr.decode(errors='replace'))
    error = float(result.stderr)
    reduced = np.frombuffer(result.stdout, dtype='<u4').reshape(-1, 3)
    if not len(reduced) or len(reduced) > len(faces) or error > error_limit * 1.001:
        raise ValueError(f'Invalid simplification result: {source}')
    if protected.any():
        source_band = Counter(map(tuple, np.sort(faces[protected], axis=1)))
        output_band = Counter(map(tuple, np.sort(reduced[np.any(
            protected_vertices[reduced], axis=1)], axis=1)))
        if source_band != output_band:
            raise ValueError(f'Protected collision faces changed: {source}')

    triangles = points[reduced]
    edges = triangles[:, 1:].astype(float) - triangles[:, :1]
    normals = np.cross(edges[:, 0], edges[:, 1])
    lengths = np.linalg.norm(normals, axis=1)
    valid = lengths != 0
    output = np.zeros(len(reduced), dtype=STL_DTYPE)
    output['vertices'] = triangles
    output['normal'][valid] = normals[valid] / lengths[valid, None]
    with destination.open('wb') as stream:
        stream.write(b'Pro450 v2 reduced MoveIt collision mesh'.ljust(80, b'\0'))
        stream.write(struct.pack('<I', len(output)))
        output.tofile(stream)
    return len(faces), len(reduced), error
