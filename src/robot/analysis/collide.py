#!/usr/bin/env python3
"""MuJoCo check: can the arm reach every square of an 8x8 board full of pieces without the hand/arm touching a neighbouring piece?

  python collide.py --arm extended_p100 --square 57 --d 70 --tau 30 --out results/arm_57mm

Board: pieces are cylinders with FIDE-like proportions (heights K 95, Q 85, B 70, N 60, R 55, P 50 mm at a 57 mm square, scaled with the
square; base diameter 45% of the height). Scenarios: `start` = the initial position (ranks 1,2,7,8), `crowd` = all 64 squares occupied with a
random piece mix (worst case). For each square we try tilts 0..tau (both signs) at the pawn and king grasp heights; a pose counts as
free when no arm geom (except the two gripper jaws touching the target piece) touches another piece or the board slab.
The base faces the board centre from the middle of the near side, pan axis `d` mm from the playing area.
"""
from __future__ import annotations

import argparse
import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "arms"))
import kin  # noqa: E402

ARMS = Path(__file__).resolve().parents[1] / "arms"
HK = {"K": 95, "Q": 85, "B": 70, "N": 60, "R": 55, "P": 50}
START = {0: "RNBQKBNR", 1: "PPPPPPPP", 6: "PPPPPPPP", 7: "RNBQKBNR"}


def build_scene(arm: str, s: float, d: float, pieces: dict, target=None, open_jaw=0.9, riser=0.0, border=0.0):
    """MjModel with the arm base placed so the pan axis is at (0, -(4s+d)) mm facing +y, and the pieces. Returns (model, data, info)."""
    xml = (ARMS / f"so101_{arm}.xml").read_text()
    root = ET.fromstring(xml)
    root.find("compiler").set("meshdir", str(ARMS / "assets"))
    wb = root.find("worldbody")
    base = [b for b in wb.findall("body") if b.get("name") == "base"][0]
    pan = np.array([0.0, -(4 * s + d) / 1000.0])
    # base frame +x = arm forward at pan 0 -> world +y: rotate +90 deg about z; pan axis sits at 0.0388 m along base +x
    yaw = np.pi / 2
    base.set("pos", f"{pan[0] - 0.0388353 * np.cos(yaw)} {pan[1] - 0.0388353 * np.sin(yaw)} {riser / 1000.0}")
    base.set("quat", f"{np.cos(yaw / 2)} 0 0 {np.sin(yaw / 2)}")
    sc = s / 57.0
    ET.SubElement(wb, "geom", name="board", type="box", size=f"{4 * s / 1000 + border / 1000} {4 * s / 1000 + border / 1000} 0.01175", pos="0 0 0.01175", group="4")
    for (f, r), p in pieces.items():
        h = HK[p] * sc / 1000.0; rad = 0.225 * h
        ET.SubElement(wb, "geom", name=f"pc_{f}_{r}", type="cylinder", size=f"{rad} {h / 2}",
                      pos=f"{(f - 3.5) * s / 1000} {(r - 3.5) * s / 1000} {0.0235 + h / 2}", group="4")
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    return m, mujoco.MjData(m), pan


def arm_geom_ids(m):
    names = {m.body(i).name for i in range(m.nbody)}
    ids = []
    for g in range(m.ngeom):
        nm = m.geom(g).name
        if nm.startswith("pc_") or nm == "board":
            continue
        if m.geom_contype[g] == 0 and m.geom_conaffinity[g] == 0:
            continue
        ids.append(g)
    return set(ids)


def pose_free(m, dd, arm_ids, q5, pan_ang, target_name, jaw=0.9):
    for j, v in zip(("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"), (pan_ang, *q5, 0.0, jaw)):
        dd.qpos[m.joint(j).qposadr[0]] = v
    mujoco.mj_forward(m, dd)
    bad = []
    for c in dd.contact[:dd.ncon]:
        g1, g2 = int(c.geom1), int(c.geom2)
        for a, b in ((g1, g2), (g2, g1)):
            if a in arm_ids and (m.geom(b).name.startswith("pc_") or m.geom(b).name == "board") and m.geom(b).name != target_name:
                bad.append(m.geom(b).name)
    return sorted(set(bad))


def run(arm, s, d, tau_max, scenario, seed=0, riser=0.0, border=0.0):
    A = kin.load(arm)
    rng = np.random.default_rng(seed)
    if scenario == "start":
        pieces = {(f, r): row[f] for r, row in START.items() for f in range(8)}
    else:
        pieces = {(f, r): rng.choice(list("PPPPPPNNBBRRQK")) for f in range(8) for r in range(8)}
    m, dd, pan = build_scene(arm, s, d, pieces, riser=riser, border=border)
    ids = arm_geom_ids(m)
    sc = s / 57.0
    res = np.full((8, 8), np.nan); why = {}
    # open-jaw hull sits around the target piece: exclude the target piece from the check (we grasp it)
    for r in range(8):
        for f in range(8):
            sq = np.array([(f - 3.5) * s, (r - 3.5) * s]) / 1000.0
            v = sq - pan; rr = np.hypot(*v) * 1000; ang = np.arctan2(v[0], v[1]) * -1  # +y forward; positive pan turns toward -x? tested below
            hk = 95 * sc
            heights = [23.5 + 0.265 * 1.67 * s, 23.5 + 0.65 * 1.67 * s]
            tgt = f"pc_{f}_{r}" if (f, r) in pieces else ""
            found = None
            for tau in sorted(np.arange(-tau_max, tau_max + 1e-9, 5.0), key=abs):
                ok_all = True; q_last = None
                for z in heights:
                    q = kin.solve(A, rr, z - riser, tau)
                    if q is None:
                        ok_all = False; break
                    pan_sign = _pan_sign(m, dd)
                    bad = pose_free(m, dd, ids, q, pan_sign * (np.arctan2(-v[0], v[1])), tgt)
                    if bad:
                        ok_all = False; why[(f, r)] = bad[:3]; break
                if ok_all:
                    found = tau; break
            res[r, f] = np.nan if found is None else found
    return res, why


_PS = {}


def _pan_sign(m, dd):
    key = id(m)
    if key not in _PS:
        dd.qpos[:] = 0
        dd.qpos[m.joint("shoulder_pan").qposadr[0]] = 0.3
        mujoco.mj_forward(m, dd)
        tcp = dd.site_xpos[m.site("gripperframe").id] - dd.body("base").xpos
        # base faces +y; a positive pan that swings the TCP toward -x corresponds to angle atan2(-x, y) > 0
        _PS[key] = 1.0 if tcp[0] < 0 else -1.0
    return _PS[key]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--arm", required=True); ap.add_argument("--square", type=float, default=57.0)
    ap.add_argument("--d", type=float, default=70.0); ap.add_argument("--tau", type=float, default=45.0)
    ap.add_argument("--riser", type=float, default=0.0); ap.add_argument("--tag", default=""); ap.add_argument("--border", type=float, default=0.0)
    ap.add_argument("--out", default="results/arm_57mm")
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    R = {}
    for scen in ("start", "crowd"):
        res, why = run(a.arm, a.square, a.d, a.tau, scen, riser=a.riser, border=a.border)
        R[scen] = dict(min_tilt=np.where(np.isnan(res), -1, res).tolist(), free_fraction=float((~np.isnan(res)).mean()))
        print(a.arm, scen, "squares collision-free:", R[scen]["free_fraction"], "worst tilt", np.nanmax(res) if (~np.isnan(res)).any() else None, flush=True)
    (out / f"collide_{a.arm}_{int(a.square)}{a.tag}.json").write_text(json.dumps(R))


if __name__ == "__main__":
    main()
