"""Voxel (hexahedral) volume mesh of a printed STL, for parts whose STL cannot be tetrahedralised (the print kit's forearm and the spring-ear plate have
sliver triangles / self-overlapping facets: gmsh and TetGen both fail on them).

The STL is repaired (pymeshfix: removes self-intersections, i.e. takes the union), voxelised at `pitch` mm, filled, and every solid voxel becomes one 8-node
brick (CalculiX C3D8I, incompatible modes: accurate in bending on a coarse staircase). Surfaces are staircase-approximated, so stress at convex corners
and holes is over-predicted (see the convergence study); a hole of 2 mm diameter is 2 elements wide at 1 mm pitch.
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
import trimesh

sys.path.append(str(Path.home() / ".local/opt/fea_tetgen"))

CORNERS = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])


def repaired(stl: Path) -> trimesh.Trimesh:
    import pymeshfix
    m = trimesh.load(stl)
    v, f = pymeshfix.clean_from_arrays(np.ascontiguousarray(m.vertices, dtype=np.float64), np.ascontiguousarray(m.faces, dtype=np.int32))
    return trimesh.Trimesh(v, f)


def voxel_mesh(stl: Path, pitch: float, repair=True):
    m = repaired(stl) if repair else trimesh.load(stl)
    vox = m.voxelized(pitch).fill()
    idx = np.argwhere(vox.matrix)
    origin = np.asarray(vox.transform)[:3, 3]                       # centre of voxel (0,0,0)
    allc = (idx[:, None, :] + CORNERS[None]).reshape(-1, 3)
    uniq, inv = np.unique(allc, axis=0, return_inverse=True)
    nodes = (uniq - 0.5) * pitch + origin
    hexa = inv.reshape(-1, 8)
    return dict(nodes=nodes, hex8=hexa, repaired_volume=float(m.volume), vox_volume=float(len(idx) * pitch ** 3))
