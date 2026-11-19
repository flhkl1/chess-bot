"""Cross-section properties of the printed links (rasterised STL sections) with the FDM shell/infill model, for the hand beam calculations.

At each x the STL is cut by the plane x=const; the (y,z) region is rasterised (0.1 mm pixels); pixels within the wall thickness of the outline
(4 x 0.42 mm side walls, 1.0 mm top, 0.6 mm bottom skin) are solid shell, the rest is 20% gyroid (stiffness fraction INFILL_E_FRAC).
Bending in the motion plane (joint axes along print y) is about y (I_y = int z^2 dE dA), lateral bending is about z (I_z)."""
from __future__ import annotations

import numpy as np
import trimesh
from matplotlib.path import Path as MPath
from scipy import ndimage

from common import INFILL_E_FRAC, WALL_T, TOP_T, BOT_T, stl_path


def section(mesh, x, px=0.1):
    s = mesh.section(plane_origin=[x, 0, 0], plane_normal=[1, 0, 0])
    if s is None:
        return None
    loops = [np.asarray(e)[:, 1:3] for e in s.discrete]
    allp = np.vstack(loops); y0, z0 = allp.min(0) - 1; y1, z1 = allp.max(0) + 1
    ys = np.arange(y0, y1, px) + px / 2; zs = np.arange(z0, z1, px) + px / 2
    Y, Z = np.meshgrid(ys, zs, indexing="ij"); pts = np.c_[Y.ravel(), Z.ravel()]
    inside = np.zeros(len(pts), bool)
    for lp in loops:
        inside ^= MPath(lp).contains_points(pts)
    m = inside.reshape(Y.shape)
    return m, Y, Z, px


def props(mesh, x, E_shell=1.0, px=0.1):
    r = section(mesh, x, px)
    if r is None:
        return None
    m, Y, Z, px = r
    d = ndimage.distance_transform_edt(m) * px                     # distance to the nearest outside pixel (outline or hole wall)
    # top / bottom skins: distance measured along z only from the outline; vertical walls use WALL_T. Approximation: skin if within TOP_T/BOT_T of a
    # +z / -z boundary in the z direction
    up = ndimage.distance_transform_edt(np.cumsum(~m[:, ::-1], axis=1)[:, ::-1] == 0) if False else None
    shell = d <= WALL_T
    # skins in z: pixel within TOP_T of the first outside pixel above (z larger) or BOT_T below
    zi = np.arange(m.shape[1])
    above = np.where(~m, zi[None, :], 10 ** 9); below = np.where(~m, zi[None, :], -10 ** 9)
    nxt = np.minimum.accumulate(above[:, ::-1], axis=1)[:, ::-1]; prv = np.maximum.accumulate(below, axis=1)
    shell |= m & (((nxt - zi[None, :]) * px) <= TOP_T) | m & (((zi[None, :] - prv) * px) <= BOT_T)
    w = np.where(m, np.where(shell, 1.0, INFILL_E_FRAC), 0.0)
    A = m.sum() * px * px; Ae = w.sum() * px * px
    zc = (w * Z).sum() / w.sum(); yc = (w * Y).sum() / w.sum()
    Iy = (w * (Z - zc) ** 2).sum() * px * px; Iz = (w * (Y - yc) ** 2).sum() * px * px
    Iy_solid = (m * (Z - (m * Z).sum() / m.sum()) ** 2).sum() * px * px
    zmax = (Z[m].max() - zc, zc - Z[m].min())
    return dict(x=x, A=A, A_eff=Ae, shell_area_frac=float((m & shell).sum() / m.sum()), Iy_eff=Iy, Iz_eff=Iz, Iy_solid=Iy_solid, zc=zc, c_top=zmax[0], c_bot=zmax[1],
                width=float(Y[m].max() - Y[m].min()), E_ratio_bend=Iy / Iy_solid)


def scan(link, ext, step=10.0):
    mesh = trimesh.load(stl_path(link, ext)); out = []
    for x in np.arange(step / 2, mesh.bounds[1][0], step):
        p = props(mesh, x)
        if p:
            out.append(p)
    return out


if __name__ == "__main__":
    import sys
    for link in ("upper", "fore"):
        for p in scan(link, 125.0, 20.0):
            print(link, f"x={p['x']:.0f} A={p['A']:.0f} shell={p['shell_area_frac']:.2f} Iy_eff={p['Iy_eff']:.0f} Iy_solid={p['Iy_solid']:.0f} ratio={p['E_ratio_bend']:.2f} Iz={p['Iz_eff']:.0f} c={p['c_top']:.1f}/{p['c_bot']:.1f}")
