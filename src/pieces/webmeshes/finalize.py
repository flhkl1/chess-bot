"""Gate result -> a piece-mesh library in the format src/pieces/blender_render.py reads (--meshlib web=OUT_DIR).

  python -I finalize.py ROOT SHEETS_DIR GATE.json OUT_DIR [MAX_FACES]

ROOT/cand/<uid>.npz, ROOT/cand_typed.json, SHEETS_DIR/tiles.json (tile number -> uid, k, type, tier) and
GATE.json = {"reject": [tile numbers], "retype": {"tile number": "K"}, "themed": [tile numbers]}  (the look by eye at the contact sheets)
-> OUT_DIR/<id>.obj (z up, base on z = 0, axis through x = y = 0, height 1; geometry only), OUT_DIR/index.json, OUT_DIR/CREDITS.md.
A mesh over MAX_FACES (default 40000) is simplified. `set` is the source model, so pieces of one set stay together; `style` comes from the source table (staunton / modern / lowpoly) and is "unsorted" where nobody sorted it (Objaverse).
"""
import collections
import json
import os
import sys

import numpy as np
import trimesh

LICENSE = {"by": "CC BY 4.0", "by-sa": "CC BY-SA 4.0", "cc0": "CC0 1.0"}

if __name__ == "__main__":
    root, sheets, gate_f, out = sys.argv[1:5]
    max_faces = int(sys.argv[5]) if len(sys.argv) > 5 else 40000
    os.makedirs(out, exist_ok=True)
    gate = json.load(open(gate_f))
    reject, themed, retype = set(gate.get("reject", [])), set(gate.get("themed", [])), {int(k): v for k, v in gate.get("retype", {}).items()}
    bad_uids = set(gate.get("reject_uids", []))
    recs = {r["uid"]: r for r in json.load(open(f"{root}/cand_typed.json" if os.path.exists(f"{root}/cand_typed.json") else f"{root}/cand.json"))}
    plates = 0
    index, credits, simplified, failed = [], {}, 0, 0
    for t in json.load(open(f"{sheets}/tiles.json")):
        if t["n"] in reject or t["uid"] in bad_uids:
            continue
        typ = retype.get(t["n"], t["type"])
        if typ not in "PNBRQK" or not typ:
            continue
        r = recs[t["uid"]]
        z = np.load(f"{root}/cand/{t['uid']}.npz")
        v, f = z[f"v_{t['k']}"].astype(np.float64), z[f"f_{t['k']}"].astype(np.int64)
        if len(f) > max_faces:
            try:
                m = trimesh.Trimesh(v, f, process=False).simplify_quadric_decimation(face_count=max_faces)
                v, f = np.asarray(m.vertices, np.float64), np.asarray(m.faces, np.int64)
                simplified += 1
            except Exception as e:  # noqa: BLE001
                failed += 1
                print("simplify failed", t["uid"], t["k"], repr(e)[:100])
                continue
        lo, hi = v.min(0), v.max(0)
        h = hi[2] - lo[2]
        bot = v[v[:, 2] < lo[2] + 0.1 * h]
        c = 0.5 * (bot[:, :2].min(0) + bot[:, :2].max(0))
        v = (v - [c[0], c[1], lo[2]]) / h
        rad = np.linalg.norm(v[:, :2], axis=1)
        g = r["groups"][t["k"]]
        if g["prof"][0] > 1.5 * max(g["prof"][1:4]):  # a thin plate under the piece, wider than its base: missed by eye
            plates += 1
            continue
        sid = r.get("set") or t["uid"]
        if any(e["set"] == sid and e["type"] == typ and np.abs(np.array(e["_prof"]) - np.array(g["prof"])).max() < 0.02 for e in index):
            continue  # the same shape again (the other colour of a set)
        mid = f"{t['uid'][:10] if len(t['uid']) == 32 else t['uid']}_{typ}{t['k']}"
        with open(os.path.join(out, mid + ".obj"), "w") as fh:
            fh.write("".join("v %.5f %.5f %.5f\n" % tuple(a) for a in v))
            fh.write("".join("f %d %d %d\n" % tuple(a + 1) for a in f))
        index.append({"id": mid, "set": sid, "type": typ, "file": mid + ".obj", "base_radius": float(rad[v[:, 2] < 0.1].max()), "max_radius": float(rad.max()), "n_faces": int(len(f)),
                      "source": r["url"], "license": LICENSE.get(r["license"], r["license"]), "author": r["author"], "title": r["name"], "tier": t["tier"], "rel_h": g["rel_h"],
                      "asym": g["asym"], "style": "themed" if t["n"] in themed else (r.get("style") or "unsorted"), "_prof": g["prof"]})
        credits[t["uid"]] = (r["name"], r["author"], r["url"], LICENSE.get(r["license"], r["license"]))
    for e in index:
        del e["_prof"]
    json.dump(index, open(os.path.join(out, "index.json"), "w"), indent=1)
    with open(os.path.join(out, "CREDITS.md"), "w") as fh:
        fh.write("# Chess piece meshes: sources\n\nGeometry only (colours and textures dropped), re-oriented and scaled to height 1; meshes over %d faces simplified.\n\n" % max_faces)
        for name, author, url, lic in sorted(credits.values(), key=lambda c: (c[1] or "", c[0])):
            fh.write(f"- \"{name}\" by {author}, {lic}, {url}\n")
    sets = collections.defaultdict(set)
    for e in index:
        sets[e["set"]].add(e["type"])
    print("meshes", len(index), "| by type", dict(collections.Counter(e["type"] for e in index)), "| simplified", simplified, "| failed", failed, "| dropped for a plate under the piece", plates)
    print("source models", len(sets), "| with all six types", sum(len(s) == 6 for s in sets.values()), "| with one type", sum(len(s) == 1 for s in sets.values()), "| themed meshes", sum(e["style"] == "themed" for e in index))
    print("licences", dict(collections.Counter(e["license"] for e in index)), "| authors", len({e["author"] for e in index}))
    print("FINAL_DONE")
