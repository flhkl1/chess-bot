"""Downloaded chess GLBs (untrusted files) -> piece candidates.

  python -I extract.py ROOT [WORKERS] [LIMIT]

ROOT/glb/<uid>.glb + ROOT/manifest.json  ->  ROOT/cand/<uid>.npz (one v_k / f_k pair per distinct piece-like shape) + ROOT/cand.json.

Per file: every mesh node is put in world space (glTF is y-up; we turn it z-up), split into connected parts, and the parts are grouped into
things that stand on the same spot (a part whose centre lies inside the footprint of a bigger part belongs to it: crown pearls, a cross, a felt disc).
Board-like slabs are dropped. A thing is kept when it is shaped like a piece (taller than wide, not a needle). Identical things of one file
(16 pawns) are folded into one group. Types come from the mesh / node names (tier A), else from the file's name when it names exactly one
type and holds one main shape (tier B), else the type is left open (tier ?). Nothing here is trusted: every kept shape goes on a contact sheet.

Output frame of each shape: z up, base on z = 0, vertical axis through x = y = 0, height 1 (the frame src/pieces/blender_render.py reads).
"""
import collections
import glob
import json
import os
import re
import sys
import time
from multiprocessing import Pool

import numpy as np
import trimesh
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

TYPES = {"P": r"pawn|peon|peón|bauer|pion|pedone|peao|peão|пешка", "N": r"knight|horse|caballo|cavalo|springer|cavalier|cavallo|pferd|конь", "B": r"bishop|alfil|bispo|l[aä]ufer|\bfou\b|alfiere|слон",
         "R": r"rook|tower|torre|turm|\btour\b|castle|ладья", "Q": r"queen|dama|reina|rainha|dame|regina|ферзь", "K": r"king|\brey\b|\brei\b|k[oö]nig|\broi\b|\bre\b|король"}
RX = {t: re.compile(p, re.I) for t, p in TYPES.items()}
NB, NS = 24, 12  # height bins and angular sectors of the shape description


def types_in(s):
    s = re.sub(r"([a-z])([A-Z])", r"\1 \2", s).replace("_", " ").replace("-", " ").replace(".", " ")
    s = re.sub(r"viking|making|parking|working|looking|baking|breaking|talking|walking|king\s*size|kingdom|smoking|stocking", " ", s, flags=re.I)  # 'king' inside other words
    return "".join(t for t, r in RX.items() if r.search(s))


def load_units(path, max_faces=1_500_000, max_units=6000, up="y"):
    """-> (nodes [name, v, f, label per face], unit table: node index, part index, lo, hi, face count)."""
    sc = trimesh.load(path, force="scene", process=False, skip_materials=True)
    nodes, total = [], 0
    for n in sc.graph.nodes_geometry:
        T, g = sc.graph[n]
        m = sc.geometry[g]
        if not hasattr(m, "faces") or len(m.faces) == 0:
            continue
        total += len(m.faces)
        if total > max_faces:
            raise ValueError("over %d faces" % max_faces)
        v = trimesh.transform_points(np.asarray(m.vertices, np.float64), T)
        if up == "y":  # glTF convention; "z" and "auto" files are taken as they are
            v = np.stack([v[:, 0], -v[:, 2], v[:, 1]], 1)
        f = np.asarray(m.faces, np.int64)
        if np.linalg.det(T[:3, :3]) < 0:
            f = f[:, ::-1]
        mm = trimesh.Trimesh(v, f, process=False)
        mm.merge_vertices()  # by position: texture seams must not cut a piece in two
        v, f = np.asarray(mm.vertices, np.float64), np.asarray(mm.faces, np.int64)
        if len(f) == 0 or not np.isfinite(v).all():
            continue
        lab = connected_component_labels(mm, len(f))
        nodes.append([f"{n} {g}", v, f, lab])
    if sum(int(n[3].max()) + 1 for n in nodes) > max_units:  # confetti: take whole nodes as the parts
        for n in nodes:
            n[3] = np.zeros(len(n[2]), np.int64)
    rows = []
    for a, (_, v, f, lab) in enumerate(nodes):
        k = int(lab.max()) + 1
        fv = v[f]
        lo, hi = np.full((k, 3), np.inf), np.full((k, 3), -np.inf)
        np.minimum.at(lo, lab, fv.min(1))
        np.maximum.at(hi, lab, fv.max(1))
        cnt = np.bincount(lab, minlength=k)
        rows += [(a, c, lo[c], hi[c], int(cnt[c])) for c in range(k)]
    return nodes, rows


def connected_component_labels(mm, n_faces):
    adj = mm.face_adjacency
    if len(adj) == 0:
        return np.arange(n_faces, dtype=np.int64)
    return np.asarray(trimesh.graph.connected_component_labels(adj, node_count=n_faces), np.int64)


def things(nodes, rows):
    """Group parts into free-standing things. -> list of (v, f, {type letter: faces named so})."""
    if not rows:
        return []
    LO, HI, CNT = np.array([r[2] for r in rows]), np.array([r[3] for r in rows]), np.array([r[4] for r in rows])
    ext = HI - LO
    horiz, height = np.maximum(ext[:, 0], ext[:, 1]), ext[:, 2]
    tall = (height >= 0.8 * horiz) & (CNT >= 20) & (height > 0)
    if not tall.any():
        return []
    big = tall & (height >= 0.3 * height[tall].max())
    ref = float(np.median(horiz[big]))
    slab = (horiz > 3.5 * ref) & (height < 0.5 * horiz)
    plate = (height < 0.08 * horiz) & (horiz >= 0.9 * ref)  # the board square or mat a piece stands on, modelled as its own part
    keep = np.flatnonzero(~slab & ~plate)
    if len(keep) == 0:
        return []
    lo, hi = LO[keep, :2], HI[keep, :2]
    c, area = 0.5 * (lo + hi), np.prod(hi - lo, axis=1)
    inside = ((c[:, None] >= lo[None]) & (c[:, None] <= hi[None])).all(2) & (area[None] >= area[:, None])
    np.fill_diagonal(inside, False)
    i, j = np.nonzero(inside)
    n_cl, cl = connected_components(coo_matrix((np.ones(len(i)), (i, j)), shape=(len(keep), len(keep))), directed=False)
    out = []
    for k in range(n_cl):
        mem = keep[cl == k]
        by_node = collections.defaultdict(list)
        for u in mem:
            by_node[rows[u][0]].append(rows[u][1])
        V, F, off, votes = [], [], 0, collections.Counter()
        for a, parts in by_node.items():
            name, v, f, lab = nodes[a]
            fs = f[np.isin(lab, parts)]
            used, inv = np.unique(fs, return_inverse=True)
            V.append(v[used])
            F.append(inv.reshape(-1, 3) + off)
            off += len(used)
            t = types_in(name)
            if len(t) == 1:
                votes[t] += len(fs)
        out.append((np.concatenate(V), np.concatenate(F), votes))
    return out


def describe(v, f, n=20000):
    """Shape numbers of one thing, or None when it is not piece-like."""
    lo, hi = v.min(0), v.max(0)
    h = float(hi[2] - lo[2])
    if h <= 0 or len(f) < 60:
        return None
    bot = v[v[:, 2] < lo[2] + 0.1 * h]
    c = 0.5 * (bot[:, :2].min(0) + bot[:, :2].max(0))
    r_v = np.linalg.norm(v[:, :2] - c, axis=1)
    if not 0.9 <= h / (2 * r_v.max() + 1e-12) <= 6:
        return None
    try:
        m = trimesh.Trimesh(v, f, process=False)
        p = np.asarray(trimesh.sample.sample_surface(m, n, seed=0)[0])
    except Exception:  # noqa: BLE001
        return None
    r, z = np.linalg.norm(p[:, :2] - c, axis=1), (p[:, 2] - lo[2]) / h
    b = np.minimum((z * NB).astype(int), NB - 1)
    s = ((np.arctan2(p[:, 1] - c[1], p[:, 0] - c[0]) + np.pi) / (2 * np.pi) * NS).astype(int) % NS
    prof, asym, asym_bins = np.zeros(NB), [], np.zeros(NB)
    for i in range(NB):
        mi = b == i
        if mi.sum() < 20:
            continue
        prof[i] = np.percentile(r[mi], 95) / h
        rs = [np.percentile(r[mi & (s == j)], 95) if (mi & (s == j)).sum() >= 5 else 0.0 for j in range(NS)]  # an empty sector counts as radius 0 (the king's cross seen edge-on)
        asym_bins[i] = np.std(rs) / h
        if sum(x > 0 for x in rs) >= 8:
            asym.append(np.std(rs) / max(np.mean(rs), 1e-9))
    vn = (v - [c[0], c[1], lo[2]]) / h
    return {"h": h, "r_max": float(r_v.max() / h), "r_base": float(r_v[v[:, 2] < lo[2] + 0.1 * h].max() / h), "asym": float(np.median(asym)) if asym else 1.0,
            "prof": prof, "asym_bins": asym_bins, "v": vn.astype(np.float32), "f": f.astype(np.int32), "area": float(m.area / h / h)}


TURNS = [np.eye(3), np.diag([1.0, -1.0, -1.0]), np.array([[1.0, 0, 0], [0, 0, -1], [0, 1, 0]]), np.array([[1.0, 0, 0], [0, 0, 1], [0, -1, 0]]),
         np.array([[0.0, 0, -1], [0, 1, 0], [1, 0, 0]]), np.array([[0.0, 0, 1], [0, 1, 0], [-1, 0, 0]])]  # each brings one of +z -z +y -y +x -x to +z


def orient(v, f):
    """A single piece in an unknown pose (printing files): stand it up. The base is round and the wider end; lying poses fail the taller-than-wide test."""
    best = None
    for k, R in enumerate(TURNS):
        d = describe(v @ R.T, f, n=6000)
        if d is None:
            continue
        score = float(np.mean(d["asym_bins"][:4])) + (0.3 if d["prof"][-4:].max() > 1.1 * d["prof"][:4].max() else 0.0) + 0.002 * k
        if best is None or score < best[0]:
            best = (score, R)
    return None if best is None else describe(v @ best[1].T, f)


def one(args):
    path, meta = args
    uid = os.path.splitext(os.path.basename(path))[0]
    rec = {"uid": uid, "name": meta.get("name", ""), "license": meta.get("license"), "author": meta.get("user"), "url": meta.get("url"), "set": meta.get("set"), "style": meta.get("style"), "groups": []}
    t0 = time.time()
    try:
        nodes, rows = load_units(path, up=meta.get("up", "y"))
        ds = []
        if meta.get("single"):  # the file is one piece: no splitting
            off, V, F = 0, [], []
            for _, v, f, _ in nodes:
                V.append(v)
                F.append(f + off)
                off += len(v)
            V, F = np.concatenate(V), np.concatenate(F)
            d = orient(V, F) if meta.get("up") == "auto" else describe(V, F)
            if d is not None:
                d["name_type"] = meta.get("type", "")
                ds.append(d)
            rec["n_things"] = 1
        else:
            th = things(nodes, rows)
            rec["n_things"] = len(th)
            for v, f, votes in th:
                d = describe(v, f)
                if d is not None:
                    top = votes.most_common(1)
                    d["name_type"] = top[0][0] if top and top[0][1] >= 0.6 * sum(votes.values()) else ""
                    ds.append(d)
        ds.sort(key=lambda d: -len(d["f"]))
        groups = []
        for d in ds:
            for g in groups:
                e = g[0]
                if abs(d["h"] - e["h"]) < 0.04 * max(d["h"], e["h"]) and np.abs(d["prof"] - e["prof"]).max() < 0.03 and abs(d["asym"] - e["asym"]) < 0.05:
                    g.append(d)
                    break
            else:
                groups.append([d])
        if len(groups) > 40:
            raise ValueError("%d different shapes: not a chess set" % len(groups))
        file_type = types_in(rec["name"])
        named = any(d["name_type"] for g in groups for d in g)
        hmax = max((g[0]["h"] for g in groups), default=1.0)
        arrays = {}
        for k, g in enumerate(groups):
            e = g[0]
            votes = collections.Counter(d["name_type"] for d in g if d["name_type"])
            t, tier = (votes.most_common(1)[0][0], "A") if votes else ("", "?")
            if not named and len(file_type) == 1 and len(groups) <= 3 and k == 0:
                t, tier = file_type, "B"
            arrays[f"v_{k}"], arrays[f"f_{k}"] = e["v"], e["f"]
            rec["groups"].append({"k": k, "type": t, "tier": tier, "count": len(g), "faces": int(len(e["f"])), "rel_h": round(e["h"] / hmax, 4), "r_base": round(e["r_base"], 4),
                                  "r_max": round(e["r_max"], 4), "asym": round(e["asym"], 4), "prof": np.round(e["prof"], 4).tolist(), "asym_bins": np.round(e["asym_bins"], 4).tolist()})
        if arrays:
            np.savez_compressed(os.path.join(os.path.dirname(os.path.dirname(path)), "cand", uid + ".npz"), **arrays)
    except Exception as e:  # noqa: BLE001
        rec["error"] = repr(e)[:160]
    rec["s"] = round(time.time() - t0, 1)
    return rec


if __name__ == "__main__":
    root = sys.argv[1]
    workers = int(sys.argv[2]) if len(sys.argv) > 2 else 4
    limit = int(sys.argv[3]) if len(sys.argv) > 3 else None
    man = {o["uid"]: o for o in json.load(open(f"{root}/manifest.json"))}
    files = sorted(f for f in glob.glob(f"{root}/glb/*") if f.lower().endswith((".glb", ".stl", ".obj")))[:limit]
    os.makedirs(f"{root}/cand", exist_ok=True)
    t0 = time.time()
    with Pool(workers, maxtasksperchild=20) as pool:
        recs = list(pool.imap_unordered(one, [(f, man.get(os.path.splitext(os.path.basename(f))[0], {})) for f in files], chunksize=2))
    recs.sort(key=lambda r: r["uid"])
    json.dump(recs, open(f"{root}/cand.json", "w"))
    G = [g for r in recs for g in r["groups"]]
    print("files", len(recs), "| errors", sum("error" in r for r in recs), "| files with candidates", sum(bool(r["groups"]) for r in recs), "| shapes", len(G), "| minutes", round((time.time() - t0) / 60, 1))
    print("tiers:", dict(collections.Counter(g["tier"] for g in G)), "| typed:", dict(collections.Counter(g["type"] for g in G if g["type"])))
    print("errors:", collections.Counter(r["error"][:60] for r in recs if "error" in r).most_common(6))
    full = [r for r in recs if len({g["type"] for g in r["groups"] if g["type"]}) == 6]
    print("files with all six types named:", len(full), "| files with 5+ open shapes:", sum(sum(g["tier"] == "?" for g in r["groups"]) >= 5 for r in recs))
    print("EXTRACT_DONE")
