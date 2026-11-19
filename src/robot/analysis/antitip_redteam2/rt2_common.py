"""Shared pieces of the second anti-tip red team (PR #66 / issue #61): wrench data, base geometry, nodes.

Wrench data (arm on base, about the pan-axis point O, body frame x = arm direction at pan 0) are the design agent's samples
(/tmp/claude-1000/structural/antitip_u140_f150.npz, antitip_rt_ws.npz; 99 MB, not committed) plus the explicit rest pose recomputed here
with the same MuJoCo arm (rest_wrench.npz, made by rt2_restpose.py).  Everything else is own code.
STL frame of Base_SO101 (mm): x across, y up (table y = 0), z along (rear -16 .. front 71), pan axis x = 0, z = 45.2.
Body frame -> STL frame: cyclic (x_b -> z_s, y_b -> x_s, z_b -> y_s), z_s = x_b + 6.3647 mm, y_s = z_b + 2.4 mm.
"""
from __future__ import annotations
import os, sys, json
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
RES = REPO / "results" / "antitip_redteam2"
SCR = Path.home() / ".cache/claude-scratch/hw-rt2"
NPZ = Path(os.environ.get("ANTITIP_NPZ", "/tmp/claude-1000/structural"))
KIT = REPO / "hardware/so101_extended_print"
G = 9.81
AXIS = np.array([0.0, 45.2])           # (x_s, z_s)
O_S = np.array([0.0, 64.8, 45.2])      # pan-axis point (x_s, y_s, z_s) mm: body z 62.4 mm + 2.4 mm table offset
BASE_KG = 0.147
BOLTS = np.array([(-35.0, -26.0), (35.0, -26.0), (-40.0, 76.0), (40.0, 76.0)])   # (x_s, z_s)


def to_s(v):
    """body-frame vectors (n,3) -> STL-frame (x_s, y_s, z_s)"""
    v = np.atleast_2d(v)
    return np.stack([v[:, 1], v[:, 2], v[:, 0]], axis=1)


def load_sets():
    """-> dict name -> (F_s (N), M_s (N.mm) about O_S in STL axes, SF target, in_working_set bool array or None)."""
    A = np.load(NPZ / "antitip_u140_f150.npz", allow_pickle=True)
    W = np.load(NPZ / "antitip_rt_ws.npz", allow_pickle=True)
    out = {}
    def put(name, F, M, SF, ws=None):
        out[name] = dict(F=to_s(F), M=to_s(M) * 1000.0, SF=SF, ws=ws)
    put("e7-e5 trace", A["e7e5_F"], A["e7e5_M"], 2.0)
    put("AlphaZero trace", np.vstack([A["az_robot0_F"], A["az_robot1_F"]]), np.vstack([A["az_robot0_M"], A["az_robot1_M"]]), 2.0)
    put("blocked TCP stall [ws]", A["fol_stall06_F"], A["fol_stall06_M"], 1.5, W["fol_stall06_ws"])
    put("human 30 N [ws]", A["fol_human30_F"], A["fol_human30_M"], 1.5, W["fol_human30_ws"])
    R = np.load(SCR / "rest_wrench.npz")
    put("rest pose + 30 N pushes", R["F"], R["M"], 1.5)
    return out


def sub(d, ws_only):
    if ws_only and d["ws"] is not None:
        m = d["ws"]; return d["F"][m], d["M"][m]
    return d["F"], d["M"]


def base_geometry():
    """feet polygon (contact on the plate), top-face polygon, lip polygon, frame body, from the build script (own call, nothing written)."""
    import trimesh
    from shapely.geometry import Polygon
    from shapely.ops import unary_union
    sys.path.insert(0, str(KIT / "tools"))
    import build_base_frame as b
    base, O, pocket, ring, lip, body = b.build()
    s = base.section(plane_origin=[0, 0.2, 0], plane_normal=[0, 1, 0])
    feet = unary_union([Polygon(e[:, [0, 2]]).buffer(0) for e in s.discrete if Polygon(e[:, [0, 2]]).buffer(0).area > 5])
    n = base.face_normals; c = base.triangles_center
    m = (n[:, 1] > 0.99) & (abs(c[:, 1] - 17.5) < 0.15)
    tri = base.triangles[m][:, :, [0, 2]]
    top = unary_union([Polygon(t).buffer(0) for t in tri if Polygon(t).area > 1e-6]).buffer(0)
    return dict(base=base, outline=O, pocket=pocket, ring=ring, lip=lip, body=body, feet=feet, top=top, builder=b)


def grid_nodes(poly, h=2.0):
    x0, z0, x1, z1 = poly.bounds
    from shapely import contains_xy
    X, Z = np.meshgrid(np.arange(x0 + h / 2, x1, h), np.arange(z0 + h / 2, z1, h))
    m = contains_xy(poly, X.ravel(), Z.ravel())
    return np.stack([X.ravel()[m], Z.ravel()[m]], axis=1)
