"""CalculiX driver: write the .inp (C3D10, per-element FDM material bins), run, parse the .dat (displacements, reactions, integration-point stresses).

Materials are transversely isotropic (print z = build direction) and scaled per element by s = f + (1-f)*INFILL_E_FRAC, where f is the sampled volume
fraction of solid shell in the element (see mesh.shell_fraction).  Stress in the solid shell material is sigma_ip / s (same strain), stress in the
infill core is INFILL_E_FRAC * sigma_ip / s.
"""
from __future__ import annotations

import re
import subprocess
import time
from pathlib import Path

import numpy as np

from common import CCX, INFILL_E_FRAC


def bin_elements(frac, nbins=10):
    edges = np.linspace(0, 1, nbins + 1)
    b = np.clip(np.digitize(frac, edges[1:-1]), 0, nbins - 1)
    fb = np.array([frac[b == k].mean() if (b == k).any() else (edges[k] + edges[k + 1]) / 2 for k in range(nbins)])
    return b, fb


def scale_of(f):
    return f + (1 - f) * INFILL_E_FRAC


def lumped_volume_weights(nodes, tet10):
    """Consistent nodal shares of element volume for C3D10 (corners -1/20, mids 1/5), or V/8 for 8-node bricks: per-element (m,k) weights*volume."""
    if tet10.shape[1] == 8:
        P = nodes[tet10]; V = np.abs((P[:, 6] - P[:, 0]).prod(axis=1))               # axis-aligned cubes
        return V, np.repeat(V[:, None] / 8.0, 8, axis=1)
    p = nodes[tet10[:, :4]]
    V = np.abs(np.einsum("mi,mi->m", np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), p[:, 3] - p[:, 0])) / 6.0
    w = np.array([-1 / 20] * 4 + [1 / 5] * 6)
    return V, V[:, None] * w[None, :]


def write_inp(path: Path, nodes, tet10, bins, fbins, mat, cases, fixes, name="job", iface_nodes=(), full_u=(0,), iterative=False, orient_mask=None):
    """cases: list of (n_nodes,3) nodal force arrays (N), one *STEP each (the factorisation is reused); fixes: list of (node, dof 1..3) set to zero.
    Output per step: integration-point stresses of all elements, displacements of `iface_nodes` (and of all nodes in steps listed in `full_u`), RF at the supports."""
    L = ["*HEADING", name, "*NODE, NSET=NALL"]
    L += [f"{i + 1},{x:.5f},{y:.5f},{z:.5f}" for i, (x, y, z) in enumerate(nodes)]
    sets = []; etype = 'C3D8I' if tet10.shape[1] == 8 else 'C3D10'
    for k in range(len(fbins)):
        for tag, mk in (("", None),) if orient_mask is None else (("A", orient_mask), ("B", ~orient_mask)):
            sel = np.where((bins == k) & (mk if mk is not None else True))[0]
            if not len(sel):
                continue
            sets.append(f"M{k}{tag}")
            L.append(f"*ELEMENT, TYPE={etype}, ELSET=M{k}{tag}")
            L += [f"{e + 1}," + ",".join(str(int(v) + 1) for v in tet10[e]) for e in sel]

    L += ["*ELSET, ELSET=EALL, GENERATE", f"1, {len(tet10)}, 1"]
    for k, f in enumerate(fbins):
        if not any(x in sets for x in (f"M{k}", f"M{k}A", f"M{k}B")):
            continue
        s = scale_of(f)
        Exy, Ez, nu, Gxz = mat["E_xy"] * s, mat["E_z"] * s, mat["nu"], mat["G_xz"] * s
        Gxy = Exy / (2 * (1 + nu)); nz = nu * Ez / Exy
        L += [f"*MATERIAL, NAME=P{k}", "*ELASTIC, TYPE=ENGINEERING CONSTANTS",
              f"{Exy:.3f},{Exy:.3f},{Ez:.3f},{nu:.4f},{nz:.4f},{nz:.4f},{Gxy:.3f},{Gxz:.3f}", f"{Gxz:.3f}"]
        if any(x in sets for x in (f"M{k}A",)):               # build axis = y: engineering constants permuted (x, y=build, z in plane)
            L += [f"*MATERIAL, NAME=P{k}A", "*ELASTIC, TYPE=ENGINEERING CONSTANTS",
                  f"{Exy:.3f},{Ez:.3f},{Exy:.3f},{nz:.4f},{nu:.4f},{nz * Ez / Exy:.4f},{Gxz:.3f},{Gxy:.3f}", f"{Gxz:.3f}"]
        for tag in ("", "A", "B"):
            if f"M{k}{tag}" in sets:
                L.append(f"*SOLID SECTION, ELSET=M{k}{tag}, MATERIAL=P{k}{'A' if tag == 'A' else ''}")
    L.append("*NSET, NSET=FIXN")
    L += [str(n + 1) for n in sorted({n for n, _ in fixes})]
    if len(iface_nodes):
        L.append("*NSET, NSET=IFACE")
        idx = [str(int(n) + 1) for n in iface_nodes]
        L += [", ".join(idx[i:i + 12]) for i in range(0, len(idx), 12)]
    L.append("*BOUNDARY")
    L += [f"{n + 1},{d},{d},0.0" for n, d in fixes]
    for si, cloads in enumerate(cases):
        L.append("*STEP")
        L.append("*STATIC, SOLVER=ITERATIVE CHOLESKY" if iterative else "*STATIC")
        L.append("*CLOAD, OP=NEW")
        nz = np.nonzero(np.abs(cloads).sum(1))[0]
        for n in nz:
            for d in range(3):
                if cloads[n, d] != 0.0:
                    L.append(f"{n + 1},{d + 1},{cloads[n, d]:.7g}")
        L.append("*NODE PRINT, NSET=" + ("NALL" if si in full_u else "IFACE") + ", FREQUENCY=1\nU")
        L += ["*NODE PRINT, NSET=FIXN, FREQUENCY=1, TOTALS=YES", "RF", "*EL PRINT, ELSET=EALL, FREQUENCY=1", "S", "*END STEP"]
    path.write_text("\n".join(L) + "\n")


def run_ccx(inp: Path, threads=4, timeout=3600):
    import os
    env = dict(os.environ, OMP_NUM_THREADS=str(threads), CCX_NPROC_EQUATION_SOLVER=str(threads), NUMBER_OF_CPUS=str(threads))
    t = time.time()
    r = subprocess.run([CCX, "-i", inp.with_suffix("").name], cwd=inp.parent, capture_output=True, text=True, env=env, timeout=timeout)
    return time.time() - t, r.stdout[-1500:] + r.stderr[-800:]


def parse_dat(path: Path, nn, ne):
    """Multi-step .dat -> list of dict(U {node: xyz}, S (ne,4,6) float32, tot (3,) total support force)."""
    steps = []; cur = None; mode = None; buf = []
    def flush():
        nonlocal buf
        if buf and cur is not None and mode in ("U", "S"):
            a = np.fromstring(" ".join(buf), sep=" ")
            if mode == "U":
                a = a.reshape(-1, 4); cur["U"] = (a[:, 0].astype(int) - 1, a[:, 1:4])
            else:
                a = a.reshape(-1, 8); nip = int(a[:, 1].max()); S = np.zeros((ne, nip, 6), np.float32); S[a[:, 0].astype(int) - 1, a[:, 1].astype(int) - 1] = a[:, 2:8]; cur["S"] = S
        buf = []
    fh = open(path)
    for line in fh:
        s = line.strip()
        if s.startswith("displacements"):
            flush(); mode = "U"
            if cur is None or "U" in cur:
                cur = {}; steps.append(cur)
        elif s.startswith("forces (fx,fy,fz) for set FIXN"):
            flush(); mode = "RF"
        elif s.startswith("total force"):
            flush(); mode = "TOT"
        elif s.startswith("stresses"):
            flush(); mode = "S"
        elif mode == "TOT" and s:
            cur["tot"] = np.array([float(v) for v in s.split()]); mode = None
        elif mode in ("U", "S") and s and (s[0].isdigit()):
            buf.append(s)
    flush(); fh.close()
    return steps


def stresses(S, s_el, f_el):
    """Per-element stress (max over integration points) of the SOLID SHELL material, plus von Mises, max principal, sigma_zz, tau_xz/yz.
    Returns dict of (ne,) arrays. For elements with f<0.02 (pure infill) the core stress is returned scaled by INFILL_E_FRAC and flagged."""
    k = np.where(f_el > 0.02, 1.0 / s_el, INFILL_E_FRAC / s_el)           # sigma_material = k * sigma_ip
    Sx = S * k[:, None, None]
    sxx, syy, szz, sxy, sxz, syz = (Sx[..., i] for i in range(6))
    vm = np.sqrt(0.5 * ((sxx - syy) ** 2 + (syy - szz) ** 2 + (szz - sxx) ** 2) + 3 * (sxy ** 2 + sxz ** 2 + syz ** 2))
    T = np.zeros(Sx.shape[:2] + (3, 3))
    T[..., 0, 0] = sxx; T[..., 1, 1] = syy; T[..., 2, 2] = szz; T[..., 0, 1] = T[..., 1, 0] = sxy; T[..., 0, 2] = T[..., 2, 0] = sxz; T[..., 1, 2] = T[..., 2, 1] = syz
    ev = np.linalg.eigvalsh(T)
    return dict(vm=vm.max(1), p1=ev[..., 2].max(1), p3=ev[..., 0].min(1), szz=szz.max(1), szz_min=szz.min(1), txz=np.abs(sxz).max(1), tyz=np.abs(syz).max(1),
                sxx=np.abs(sxx).max(1), syy=np.abs(syy).max(1), syy_signed=syy.max(1), txy=np.abs(sxy).max(1))
