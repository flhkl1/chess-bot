"""Second-order tetrahedral volume meshes (gmsh) of the printed STLs, with local refinement, plus FDM shell/infill element weights."""
from __future__ import annotations

import time
from pathlib import Path

import numpy as np

from common import SCRATCH, WALL_T, TOP_T, BOT_T


def _import_gmsh():
    import gmsh
    return gmsh


def mesh_stl(stl: Path, h: float, refine=(), h_surface: float | None = None, angle=np.pi / 4, curv=12, tag=None, verbose=False, algo3d=1, reparam=True, curve_angle=np.pi):
    """Mesh an STL. h = global max size; refine = [(x,y,z,radius,h_local), ...] balls; h_surface = optional size near all surfaces (distance<2*h_surface).
    Returns dict(nodes (n,3) mm, tet4 (m,4), tet10 (m,10) in CalculiX/Abaqus order, seconds)."""
    gmsh = _import_gmsh(); t0 = time.time()
    gmsh.initialize(); gmsh.option.setNumber("General.Terminal", 1 if verbose else 0)
    gmsh.option.setNumber("Mesh.StlRemoveDuplicateTriangles", 1)
    try:
        gmsh.model.add("m"); gmsh.merge(str(stl))
        gmsh.model.mesh.classifySurfaces(angle, True, reparam, curve_angle)
        gmsh.model.mesh.createGeometry()
        s = gmsh.model.getEntities(2)
        sl = gmsh.model.geo.addSurfaceLoop([x[1] for x in s]); gmsh.model.geo.addVolume([sl]); gmsh.model.geo.synchronize()
        fields = []
        for i, (x, y, z, r, hl) in enumerate(refine):
            f = gmsh.model.mesh.field.add("Ball"); gmsh.model.mesh.field.setNumber(f, "VIn", hl); gmsh.model.mesh.field.setNumber(f, "VOut", h)
            for k, v in (("XCenter", x), ("YCenter", y), ("ZCenter", z), ("Radius", r), ("Thickness", r)):
                gmsh.model.mesh.field.setNumber(f, k, v)
            fields.append(f)
        if h_surface:
            fd = gmsh.model.mesh.field.add("Distance"); gmsh.model.mesh.field.setNumbers(fd, "SurfacesList", [x[1] for x in s]); gmsh.model.mesh.field.setNumber(fd, "Sampling", 40)
            ft = gmsh.model.mesh.field.add("Threshold"); gmsh.model.mesh.field.setNumber(ft, "InField", fd)
            gmsh.model.mesh.field.setNumber(ft, "SizeMin", h_surface); gmsh.model.mesh.field.setNumber(ft, "SizeMax", h)
            gmsh.model.mesh.field.setNumber(ft, "DistMin", 0.5 * h_surface); gmsh.model.mesh.field.setNumber(ft, "DistMax", 3 * h_surface)
            fields.append(ft)
        if fields:
            fm = gmsh.model.mesh.field.add("Min"); gmsh.model.mesh.field.setNumbers(fm, "FieldsList", fields); gmsh.model.mesh.field.setAsBackgroundMesh(fm)
            gmsh.option.setNumber("Mesh.MeshSizeExtendFromBoundary", 0); gmsh.option.setNumber("Mesh.MeshSizeFromPoints", 0)
        gmsh.option.setNumber("Mesh.MeshSizeMax", h)
        gmsh.option.setNumber("Mesh.MeshSizeMin", min([h / 4] + [r[4] for r in refine] + ([h_surface] if h_surface else [])) * 0.8)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", curv)
        gmsh.option.setNumber("Mesh.Algorithm3D", algo3d)
        gmsh.option.setNumber("Mesh.SecondOrderLinear", 1)       # straight-sided tet10: curved mid-nodes gave inverted elements at holes
        gmsh.model.mesh.generate(3); gmsh.model.mesh.setOrder(2)
        ids, xyz, _ = gmsh.model.mesh.getNodes(); xyz = xyz.reshape(-1, 3)
        order = np.argsort(ids); ids = ids[order]; xyz = xyz[order]
        et, _, conn = gmsh.model.mesh.getElements(3)
        ti = [i for i, e in enumerate(et) if e == 11]
        conn = np.array(conn[ti[0]], dtype=np.int64).reshape(-1, 10)
        idx = np.searchsorted(ids, conn)
        # gmsh tet10 order -> CalculiX C3D10: swap local nodes 8 and 9 (0-based)
        t10 = idx[:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]]
        return dict(nodes=xyz, tet4=t10[:, :4].copy(), tet10=t10, seconds=time.time() - t0)
    finally:
        gmsh.finalize()


def box_mesh(L, b, hgt, h):
    """Structured-ish gmsh mesh of a box (for the cantilever patch test); x in [0,L]."""
    gmsh = _import_gmsh(); gmsh.initialize(); gmsh.option.setNumber("General.Terminal", 0)
    try:
        gmsh.model.add("b"); gmsh.model.occ.addBox(0, 0, 0, L, b, hgt); gmsh.model.occ.synchronize()
        gmsh.option.setNumber("Mesh.MeshSizeMax", h); gmsh.option.setNumber("Mesh.MeshSizeMin", h)
        gmsh.model.mesh.generate(3); gmsh.model.mesh.setOrder(2)
        ids, xyz, _ = gmsh.model.mesh.getNodes(); xyz = xyz.reshape(-1, 3); order = np.argsort(ids); ids = ids[order]; xyz = xyz[order]
        et, _, conn = gmsh.model.mesh.getElements(3); ti = [i for i, e in enumerate(et) if e == 11]
        idx = np.searchsorted(ids, np.array(conn[ti[0]], dtype=np.int64).reshape(-1, 10))
        t10 = idx[:, [0, 1, 2, 3, 4, 5, 6, 7, 9, 8]]
        return dict(nodes=xyz, tet4=t10[:, :4].copy(), tet10=t10)
    finally:
        gmsh.finalize()


def shell_fraction(mesh_stl_path: Path, nodes, tet4, wall=WALL_T, top=TOP_T, bot=BOT_T, nsamp=4, seed=0, flip=False, build_y_below_x=None):
    """Fraction of each element's volume that is printed as solid shell (perimeter walls, top/bottom skins, anything within a wall of a surface).
    Sampled with `nsamp` random barycentric points per element; a point is 'shell' when its distance to the STL surface is below the local
    shell thickness (walls on vertical surfaces, `top` on +z faces, `bot` on -z faces; overhang skins use the wall value).  Returns (n_el,)."""
    import trimesh
    from scipy.spatial import cKDTree
    m = trimesh.load(mesh_stl_path)
    pts, fidx = trimesh.sample.sample_surface(m, 400000, seed=seed)
    nrm = m.face_normals[fidx]
    tree = cKDTree(pts)
    rng = np.random.default_rng(seed)
    if tet4.shape[1] == 8:                                                     # bricks: trilinear shape functions at random points
        xi = rng.random((len(tet4), nsamp, 3)); c = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])
        w = np.prod(np.where(c[None, None] == 1, xi[:, :, None, :], 1 - xi[:, :, None, :]), axis=3)       # (m, ns, 8)
    else:
        w = rng.dirichlet(np.ones(4), size=(len(tet4), nsamp))                # (m, ns, 4)
    P = np.einsum("mnk,mkd->mnd", w, nodes[tet4])
    d, i = tree.query(P.reshape(-1, 3)); n = nrm[i]
    if flip:                                    # part printed upside down relative to the frame of the nodes
        top, bot = bot, top
    if build_y_below_x is not None:              # pieces with x < build_y_below_x are printed with the layer normal along y
        ny = np.where(P.reshape(-1, 3)[:, 0] < build_y_below_x, n[:, 1], n[:, 2])
        thick = np.where(ny > 0.7, top, np.where(ny < -0.7, bot, wall))
    else:
        thick = np.where(n[:, 2] > 0.7, top, np.where(n[:, 2] < -0.7, bot, wall))
    return (d < thick).reshape(len(tet4), nsamp).mean(1)
