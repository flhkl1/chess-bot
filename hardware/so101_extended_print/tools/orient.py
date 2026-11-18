"""Lay a part flat on the bed with the least overhang (same rule as build_oriented.py)."""
import numpy as np, trimesh
def drop(m):
    m = m.copy(); m.apply_translation(-m.bounds[0]); return m
def overhang(m, ang=45.0):
    n = m.face_normals; a = m.area_faces
    low = m.triangles[:, :, 2].min(axis=1) > m.bounds[0][2] + 0.3
    return float(a[(n[:, 2] < -np.cos(np.radians(ang))) & low].sum())
def best_flat(m):
    best = None
    for rx in (0, 90, 180, 270):
        for ry in (0, 90, 180, 270):
            T = trimesh.transformations.concatenate_matrices(trimesh.transformations.rotation_matrix(np.radians(ry), [0, 1, 0]),
                                                             trimesh.transformations.rotation_matrix(np.radians(rx), [1, 0, 0]))
            q = m.copy(); q.apply_transform(T); q = drop(q); key = (round(q.extents[2], 0), overhang(q))
            if best is None or key < best[0]: best = (key, q)
    return best[1]
