"""Local (sub-model) FE of the two steel-pin bosses of the spring anchors (#136 / #151): the upper-arm ear boss and the shoulder-bracket base boss.
The global PLA FE (2.4 / 1.8 mm bricks) does not resolve the 5.3 mm hole; this crops the printed STL around the hole (+-R mm), meshes it with a voxel hex grid
(C3D8I, pitch H mm, the hole cylinder is already in the STL), transversely isotropic PLA (Bambu TDS, build axis = print z), the boss modelled SOLID (5 walls x 0.42 mm
= 2.1 mm around a 5.3 hole in an 11 mm A/F collar is all wall), cut faces fixed.  The M5 bolt is rigid; it bears on the hole wall with a cosine pressure over ARC degrees,
outer-end reaction R_o = F(1 + a/s) over c = 2 mm at the collar face and inner-end reaction R_i = F a/s (opposite) over c at the inner end (same model as tools/spring_pin_check.py).
Unit load (1 N) in 24 directions (15 deg steps) in the plane normal to the hole axis; stresses scale linearly with F.
  python tools/boss_local_fe.py arm|bracket [--h 0.5] [--arc 180] [--dirs 24] [--only-dir DEG ...] [--threads 4]   -> results/structural/fe/boss_local_<boss>_h<H>_arc<ARC>.json
Run with ~/.cache/claude-scratch/hw/geo/bin/python (trimesh numpy scipy); CalculiX at ~/.local/opt/ccx/bin/ccx.  Big files under ~/.cache/claude-scratch/printprep/fe/ (removed at the end)."""
import argparse, json, math, pathlib, shutil, subprocess, sys, time
import numpy as np, trimesh
ROOT = pathlib.Path(__file__).resolve().parents[1]; REPO = ROOT.parents[1]
CCX = str(pathlib.Path.home() / ".local/opt/ccx/bin/ccx")
WORK = pathlib.Path.home() / ".cache/claude-scratch/printprep/fe"
# Bambu PLA TDS (common.MAT["PLA_TDS"]); allowables as run_fe.allowables(kd = 0.5)
MAT = dict(E_xy=2680.0, E_z=2160.0, nu=0.35, G_xz=800.0, sy_xy=39.0, sy_z_nom=35.0, tau_z_nom=21.0); KD = 0.5
SIG_Z, TAU_Z, SY_XY = MAT["sy_z_nom"] * (1 - KD), MAT["tau_z_nom"] * (1 - KD), MAT["sy_xy"]
# boss specs in the PRINT frame (derived from the world STLs by an affine fit, see report): transverse centre (index pair), axis index, outer-face / inner-end axial position, hole radius
BOSS = {
    "arm": dict(stl="stl/long_arm/Upper_arm_SO101_plus140_spring.stl", axis=0, uv=(1, 2), centre=(212.22, 37.536), outer=15.778, inner=25.378, L=9.5, a0=2.3,
                world_dirs=dict(pin_rel=(-25.0, 58.0), other_rel=(-110.0, 40.0))),
    "bracket": dict(stl="stl/springs/Rotation_Pitch_SO101_springpost.stl", axis=2, uv=(0, 1), centre=(8.0, 8.0), outer=6.99, inner=34.0, L=27.0, a0=2.3,
                world_dirs=dict(pin_rel=(-110.0, 40.0), other_rel=(-25.0, 58.0))),
}
HOLE_R = 2.65; C_CONTACT = 2.0; R_CROP = 18.0; R_OUT = 8.0          # hole radius, contact length per end, crop half-width, radius of the output region (stress statistics)
def voxel_mesh(mesh, b, h):
    ax, (iu, iv) = b["axis"], b["uv"]; cu, cv = b["centre"]
    lo = mesh.bounds[0].copy(); hi = mesh.bounds[1].copy()
    lo[iu], hi[iu] = cu - R_CROP, cu + R_CROP; lo[iv], hi[iv] = cv - R_CROP, cv + R_CROP
    box = trimesh.creation.box(bounds=[lo - 1.0, hi + 1.0]); mesh = trimesh.boolean.intersection([mesh, box], engine="manifold")       # crop first: ray tests on the whole 282 mm link needed GBs of RAM
    org = np.zeros(3); org[iu] = cu - round(R_CROP / h) * h; org[iv] = cv - round(R_CROP / h) * h      # grid node exactly on the hole axis
    org[ax] = math.floor(lo[ax] / h) * h
    n = np.ceil((hi - org) / h).astype(int); n[iu] = n[iv] = 2 * round(R_CROP / h)
    ii = np.stack(np.meshgrid(*[np.arange(k) for k in n], indexing="ij"), -1).reshape(-1, 3)
    cen = org + (ii + 0.5) * h
    keep = np.ones(len(cen), bool)
    inside = np.zeros(len(cen), bool); CH = 4000
    cand = np.where((cen >= mesh.bounds[0] - h).all(1) & (cen <= mesh.bounds[1] + h).all(1))[0]
    for s in range(0, len(cand), CH):
        sel = cand[s:s + CH]; inside[sel] = mesh.contains(cen[sel])
    cells = ii[inside]; return org, n, cells
def build(mesh, b, h):
    org, n, cells = voxel_mesh(mesh, b, h)
    key = lambda c: (c[..., 0] * (n[1] + 1) + c[..., 1]) * (n[2] + 1) + c[..., 2]
    corner = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])
    nodes_idx = (cells[:, None, :] + corner[None]).reshape(-1, 3)
    kk = key(nodes_idx); uk, inv = np.unique(kk, return_inverse=True)
    elems = inv.reshape(-1, 8)
    first = np.zeros(len(uk), int); first[inv] = np.arange(len(inv))
    nodes = org + nodes_idx[first] * h
    return nodes, elems, cells, org, n
def write_inp(path, nodes, elems, fixed, loads, region_el, name):
    E, Ez, nu, G = MAT["E_xy"], MAT["E_z"], MAT["nu"], MAT["G_xz"]; Gxy = E / (2 * (1 + nu)); nz = nu * Ez / E
    L = ["*HEADING", name, "*NODE, NSET=NALL"] + [f"{i + 1},{x:.5f},{y:.5f},{z:.5f}" for i, (x, y, z) in enumerate(nodes)]
    L += ["*ELEMENT, TYPE=C3D8I, ELSET=EALL"] + [f"{e + 1}," + ",".join(str(int(v) + 1) for v in el) for e, el in enumerate(elems)]
    L += ["*ELSET, ELSET=EREG"] + [", ".join(str(int(e) + 1) for e in region_el[i:i + 12]) for i in range(0, len(region_el), 12)]
    L += ["*MATERIAL, NAME=PLA", "*ELASTIC, TYPE=ENGINEERING CONSTANTS", f"{E:.3f},{E:.3f},{Ez:.3f},{nu:.4f},{nz:.4f},{nz:.4f},{Gxy:.3f},{G:.3f}", f"{G:.3f}",
          "*SOLID SECTION, ELSET=EALL, MATERIAL=PLA", "*NSET, NSET=FIXN"] + [", ".join(str(int(v) + 1) for v in fixed[i:i + 12]) for i in range(0, len(fixed), 12)]
    L += ["*BOUNDARY", "FIXN,1,3"]
    for f in loads:
        L += ["*STEP", "*STATIC", "*CLOAD, OP=NEW"]
        for nd in np.nonzero(np.abs(f).sum(1))[0]:
            for d in range(3):
                if f[nd, d] != 0.0: L.append(f"{nd + 1},{d + 1},{f[nd, d]:.7g}")
        L += ["*EL PRINT, ELSET=EREG, FREQUENCY=1", "S", "*END STEP"]
    pathlib.Path(path).write_text("\n".join(L) + "\n")
def parse_dat(path, ne):
    steps = []; buf = []
    def flush():
        if buf:
            a = np.array(" ".join(buf).split(), float).reshape(-1, 8); steps.append((a[:, 0].astype(int) - 1, a[:, 2:8]))
            buf.clear()
    for line in open(path):
        s = line.strip()
        if s.startswith("stresses"): flush()
        elif s and (s[0].isdigit()): buf.append(s)
    flush(); return steps
def wall_nodes(nodes, elems, cells, b, h, org, n):
    """Nodes on the hole wall: shared by a solid cell and an empty cell, within 1.2 h of the hole radius.  Returns indices and radial unit vectors in (u, v)."""
    ax, (iu, iv) = b["axis"], b["uv"]; cu, cv = b["centre"]
    occ = np.zeros(tuple(n), bool); occ[tuple(cells.T)] = True
    cnt = np.zeros(len(nodes), int)
    corner = np.array([[0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0], [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1]])
    idx = np.rint((nodes - org) / h).astype(int)
    full = np.ones(len(nodes), bool)
    for c in (np.array(c) for c in [(-1, -1, -1), (0, -1, -1), (-1, 0, -1), (0, 0, -1), (-1, -1, 0), (0, -1, 0), (-1, 0, 0), (0, 0, 0)]):
        q = idx + c; ok = ((q >= 0) & (q < n)).all(1); occv = np.zeros(len(nodes), bool); occv[ok] = occ[tuple(q[ok].T)]; full &= occv
    r = np.hypot(nodes[:, iu] - cu, nodes[:, iv] - cv)
    wall = (~full) & (r < HOLE_R + 1.2 * h) & (r > 0.5)
    return np.where(wall)[0], r
def load_cases(nodes, wall, r, b, thetas, arc, dn=None):
    ax, (iu, iv) = b["axis"], b["uv"]; cu, cv = b["centre"]
    s = b["L"] - C_CONTACT; a = b["a0"] + C_CONTACT / 2; Ro, Ri = 1 + a / s, a / s          # per newton
    t = nodes[wall, ax]; phi = np.arctan2(nodes[wall, iv] - cv, nodes[wall, iu] - cu)
    zone_o = (t < b["outer"] + C_CONTACT + 1e-6); zone_i = (t > b["inner"] - C_CONTACT - 1e-6)
    out = []
    for th in thetas:
        d = np.array([math.cos(th), math.sin(th)]); f = np.zeros((len(nodes), 3))
        w = np.maximum(0.0, np.cos(phi - th)); w[np.abs(((phi - th + math.pi) % (2 * math.pi)) - math.pi) > math.radians(arc / 2)] = 0.0
        rad = np.stack([np.cos(phi), np.sin(phi)], 1)
        for zone, R, sgn in ((zone_o, Ro, +1), (zone_i, Ri, -1)):
            ww = w * zone; proj = (ww * (rad @ d)).sum()                                    # normalise so the component along d of the resultant is R newton
            fu = sgn * R * ww[:, None] * rad / proj
            f[wall, iu] += fu[:, 0]; f[wall, iv] += fu[:, 1]
        out.append(f)
    return out
def stresses(S):
    """Per-element max over integration points of: p1, szz+, layer shear, von Mises."""
    sxx, syy, szz, sxy, sxz, syz = (S[:, i] for i in range(6))                       # CalculiX order xx yy zz xy yz zx -> (sxx,syy,szz,sxy,syz,szx)
    sxx, syy, szz, sxy, syz, sxz = S[:, 0], S[:, 1], S[:, 2], S[:, 3], S[:, 4], S[:, 5]
    T = np.zeros((len(S), 3, 3)); T[:, 0, 0], T[:, 1, 1], T[:, 2, 2] = sxx, syy, szz; T[:, 0, 1] = T[:, 1, 0] = sxy; T[:, 0, 2] = T[:, 2, 0] = sxz; T[:, 1, 2] = T[:, 2, 1] = syz
    p1 = np.linalg.eigvalsh(T)[:, 2]
    return p1, szz, np.maximum(np.abs(sxz), np.abs(syz))
def main():
    ap = argparse.ArgumentParser(); ap.add_argument("boss", choices=list(BOSS)); ap.add_argument("--h", type=float, default=0.5); ap.add_argument("--arc", type=float, default=180.0)
    ap.add_argument("--dirs", type=int, default=24); ap.add_argument("--only-dir", type=float, nargs="*"); ap.add_argument("--threads", type=int, default=4); ap.add_argument("--keep", action="store_true")
    a = ap.parse_args(); b = BOSS[a.boss]; t0 = time.time(); WORK.mkdir(parents=True, exist_ok=True)
    mesh = trimesh.load(ROOT / b["stl"]); h = a.h
    nodes, elems, cells, org, n = build(mesh, b, h)
    ax, (iu, iv) = b["axis"], b["uv"]; cu, cv = b["centre"]
    cen = nodes[elems].mean(1)
    ru = np.hypot(cen[:, iu] - cu, cen[:, iv] - cv)
    fixed = np.where((np.abs(nodes[:, iu] - cu) > R_CROP - 1e-6) | (np.abs(nodes[:, iv] - cv) > R_CROP - 1e-6))[0]
    region_el = np.where(ru < R_OUT)[0]
    wall, r = wall_nodes(nodes, elems, cells, b, h, org, n)
    # effective hole radius of the voxel hole (area-equivalent) as a check
    thetas = [math.radians(d) for d in (a.only_dir if a.only_dir else np.arange(a.dirs) * 360.0 / a.dirs)]
    loads = load_cases(nodes, wall, r, b, thetas, a.arc)
    tag = f"{a.boss}_h{h:g}_arc{a.arc:g}" + ("_sel" if a.only_dir else ""); inp = WORK / f"{tag}.inp"
    write_inp(inp, nodes, elems, fixed, loads, region_el, tag)
    print(f"{tag}: nodes {len(nodes)}, elems {len(elems)}, fixed {len(fixed)}, wall nodes {len(wall)}, region elems {len(region_el)}, mesh {time.time() - t0:.0f} s", flush=True)
    env = dict(__import__("os").environ, OMP_NUM_THREADS=str(a.threads), CCX_NPROC_EQUATION_SOLVER=str(a.threads), NUMBER_OF_CPUS=str(a.threads))
    t1 = time.time(); r_ = subprocess.run([CCX, "-i", inp.with_suffix("").name], cwd=WORK, capture_output=True, text=True, env=env); print(f"ccx {time.time() - t1:.0f} s", r_.stdout[-300:], r_.stderr[-300:], flush=True)
    steps = parse_dat(WORK / f"{tag}.dat", len(elems)); assert len(steps) == len(thetas), (len(steps), len(thetas))
    # per unit force; scale by F.  Statistics over the region: max and the 99.9 percentile of the per-element max
    res = []
    vol_eq = len(cells) * h ** 3
    for th, (eid, S) in zip(thetas, steps):
        p1, szz, tau = stresses(S)
        # S rows are per integration point: group by element (8 ip each)
        nip = len(S) // len(region_el); p1 = p1.reshape(-1, nip).max(1); szz = szz.reshape(-1, nip).max(1); tau = tau.reshape(-1, nip).max(1)
        li = np.sqrt((np.maximum(szz, 0) / SIG_Z) ** 2 + (tau / TAU_Z) ** 2)
        ie = int(np.argmax(li)); ce = cen[region_el[ie]]; where = dict(r_mm=round(float(ru[region_el[ie]]), 2), axial_mm=round(float(ce[ax]), 2), axial_from_outer_face=round(float(ce[ax] - b["outer"]), 2), uv=[round(float(ce[iu] - cu), 2), round(float(ce[iv] - cv), 2)])
        res.append(dict(dir_deg=round(math.degrees(th), 1), max_layer_index_at=where, p1_max=float(p1.max()), p1_p999=float(np.percentile(p1, 99.9)), szz_max=float(szz.max()), tau_max=float(tau.max()), tau_p999=float(np.percentile(tau, 99.9)),
                        layer_index_max=float(li.max()), layer_index_p999=float(np.percentile(li, 99.9))))
    out = dict(boss=a.boss, h=h, arc=a.arc, n_elem=len(elems), n_nodes=len(nodes), n_wall_nodes=len(wall), unit="MPa per N of spring force F (apply to F in N)", allowables=dict(in_plane=SY_XY, sig_z=SIG_Z, tau_z=TAU_Z), per_direction=res,
               worst_p1_p999=max(x["p1_p999"] for x in res), worst_layer_index_p999=max(x["layer_index_p999"] for x in res), seconds=time.time() - t0)
    od = REPO / "results/structural/fe"; od.mkdir(parents=True, exist_ok=True); (od / f"boss_local_{tag}.json").write_text(json.dumps(out, indent=1)); print(json.dumps({k: v for k, v in out.items() if k != "per_direction"}))
    if not a.keep:
        for ext in (".inp", ".dat", ".frd", ".sta", ".cvg", ".12d", ".rout"): (WORK / f"{tag}{ext}").unlink(missing_ok=True)
if __name__ == "__main__": main()
