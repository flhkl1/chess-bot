# ruff: noqa: E741
"""Blender side of the closed-loop simulation: keeps one scene and renders the wrist camera wherever the controller puts it.

  blender -b -P blender_scene.py -- --web REPO/src/pieces/yolo/canon/synth/render_web.py --port 6011 --size 1280x720 [render_web's arguments]

render_web.py (the synthetic-data scene: web piece meshes, random board, lights, clutter) is loaded without its call to main, like
src/board/corners/render_wrist.py. Requests come over multiprocessing.connection (localhost, authkey b"loop"), one dict each:
  scene  {idx, fen, cam, out, target:[f, r], offset:[dx, dy], hinge}: build a new scene (render_web's render_one with the given camera,
         which renders frame `out`), move the target piece by `offset` squares and return the truth: every piece's base and top
         (board units), and the target's radius profile.
  render {cam, out, held, grip, moved}: move the camera (and, with held = 4x4 board pose, the target piece with it) and render to `out`;
         grip = [[k, 4x4 board pose], ...] poses the gripper's mesh k (loaded by the scene request's grip_meshes), moved = [[i, 4x4], ...]
         puts piece i (index into the scene's piece list) at delta @ its pose at scene time (the contact simulation's motion).
  put    {T}: leave the target piece at board pose T (after a release).
The scene request may carry grip_meshes = [[stl path, rgba], ...] (metres): imported after the scene is built, scaled to board units.
  quit
Board units throughout (the board spans -4..4, x = files a..h, y = ranks 1..8, z up); cam = [K, R, t], x_cam = R X + t, OpenCV axes.
"""
import argparse
import json
import math
import random
import sys
import time
import types
from multiprocessing.connection import Listener

import bpy
import numpy as np
from mathutils import Matrix, Vector

argv = sys.argv[sys.argv.index("--") + 1:]
ap = argparse.ArgumentParser()
ap.add_argument("--web", required=True)
ap.add_argument("--port", type=int, default=6011)
ap.add_argument("--size", default="1280x720")
L_ARGS, rest = ap.parse_known_args(argv)
sys.argv = sys.argv[: sys.argv.index("--") + 1] + rest
W, H = map(int, L_ARGS.size.split("x"))

src = open(L_ARGS.web).read().rstrip()
assert src.endswith('NS["main"]()'), "render_web.py no longer ends with the call to main"
G = {"__name__": "render_web", "__file__": L_ARGS.web}
exec(compile(src[: -len('NS["main"]()')], L_ARGS.web, "exec"), G)
NS, A = G["NS"], G["A"]
G["SIZES"][:] = [(W, H)]
CAM = {}


def sample_camera(rnd, W_, H_):
    K, R, t = (np.array(CAM[k], float) for k in ("K", "R", "t"))
    C = -R.T @ t
    return K, R, t, Vector(C.tolist()), math.asin(max(-1.0, min(1.0, float(R[2, 2] * -1))))


def set_cam(K, R, t):
    K, R, t = (np.asarray(v, float) for v in (K, R, t))
    sc = bpy.context.scene
    ob = sc.camera
    ob.data.sensor_fit = "HORIZONTAL"
    ob.data.sensor_width = 36.0
    ob.data.lens = K[0, 0] / W * 36.0
    ob.data.shift_x = -(K[0, 2] - W / 2) / W
    ob.data.shift_y = (K[1, 2] - H / 2) / W
    C = -R.T @ t
    M = np.eye(4)
    M[:3, :3] = R.T @ np.diag([1, -1, -1])
    M[:3, 3] = C
    ob.matrix_world = Matrix(M.tolist())


def add_hinge(r):
    bd = bpy.data.objects.get("board")
    if bd is None:
        return 0.0
    half = float(max(abs(v.co.x) for v in bd.data.vertices))
    g = r.uniform(0.03, 0.09)
    v = r.uniform(0.01, 0.12)
    NS["mesh_obj"]("hinge", NS["box"](0, 0, 0, 2 * half, g, 0.004), smooth=False, mat=NS["flat_mat"]("hinge", (v, v, v), r.uniform(0.3, 0.8)))
    return g


def profile(ob, n=24):
    """Radius of the piece about its own axis in n height bands (board units), from its mesh."""
    V = np.asarray(G["verts"](ob))
    M = np.array(ob.matrix_world)
    s = float(np.linalg.norm(M[:3, 0]))
    z = V[:, 2] * s
    r = np.linalg.norm(V[:, :2], axis=1) * s
    hz = float(z.max())
    # the silhouette: the outermost vertex in fine height bins, linear between the bins that hold vertices (a low-poly piece has its
    # vertices on a few rings only: a band between two rings is NOT empty, its radius runs between theirs along the surface)
    fine = np.linspace(0, hz, 8 * n + 1)
    k = np.clip(np.searchsorted(fine, z, side="right") - 1, 0, len(fine) - 2)
    env = np.full(len(fine) - 1, np.nan)
    np.fmax.at(env, k, r)
    zc = (fine[:-1] + fine[1:]) / 2
    ok = np.isfinite(env)
    env = np.interp(zc, zc[ok], env[ok])
    edges = np.linspace(0, hz, n + 1)
    rad = [float(env[(zc >= a) & (zc <= b)].max()) for a, b in zip(edges[:-1], edges[1:])]
    return {"height": hz, "z": edges[1:].tolist(), "r": rad}


STATE = {}


def scene(req):
    CAM.update(K=req["cam"][0], R=req["cam"][1], t=req["cam"][2])
    a = types.SimpleNamespace(seed=req.get("seed", A.seed), samples=req.get("samples", A.samples), p_occ=0.0, piece_source="web",
                              out=req["out_dir"])
    rec = G["render_one"](req["idx"], req["fen"], a, A.assets, STATE["lib"])
    tf, tr = req["target"]
    hit = [m for m in G["LAST"] if m["f"] == tf and m["r"] == tr]
    if not hit:
        return {"ok": False, "why": "no piece on the target square"}
    ob = hit[0]["ob"]
    ob.location.x += req["offset"][0]
    ob.location.y += req["offset"][1]
    r = random.Random(req["idx"] * 7 + 3)
    hinge = add_hinge(r) if req.get("hinge") else 0.0
    bpy.context.view_layer.update()
    STATE.update(target=ob, home=np.array(ob.matrix_world), obs=[m["ob"] for m in G["LAST"]],
                 homes=[np.array(m["ob"].matrix_world) for m in G["LAST"]], grip=[])
    pcs = []
    for m in G["LAST"]:
        M = np.array(m["ob"].matrix_world)
        pcs.append({"f": m["f"], "r": m["r"], "t": m["t"], "side": m["side"], "xy": M[:2, 3].tolist(), "z": float(M[2, 3]),
                    "fallen": bool(m.get("fallen")), "target": m["ob"] is ob, "profile": profile(m["ob"])})
    for k, (f, rgba) in enumerate(req.get("grip_meshes") or []):
        STATE["grip"].append(add_grip_mesh(f, rgba, k))
    return {"ok": True, "pieces": pcs, "target_pose": np.array(ob.matrix_world).tolist(), "profile": profile(ob), "hinge": hinge,
            "frame": rec.get("frame"), "img": rec.get("img")}


def render(req):
    t0 = time.time()
    set_cam(*req["cam"])
    sc = bpy.context.scene
    if req.get("samples"):
        sc.cycles.samples = req["samples"]
    if req.get("held") is not None:
        STATE["target"].matrix_world = Matrix(np.asarray(req["held"], float).tolist())
    for i, D in req.get("moved") or []:
        STATE["obs"][i].matrix_world = Matrix((np.asarray(D, float) @ STATE["homes"][i]).tolist())
    for k, M in req.get("grip") or []:
        ob = STATE["grip"][k]
        ob.matrix_world = Matrix(np.asarray(M, float).tolist())
        ob.hide_render = False
    sc.render.filepath = req["out"]
    sc.view_settings.exposure = float(req.get("ev") or 0.0)      # the camera's exposure, stops from the scene's own (auto exposure)
    bpy.ops.render.render(write_still=True)
    return {"ok": True, "sec": time.time() - t0}


def add_grip_mesh(path, rgba, k):
    """One gripper part (an STL in metres) as a board-unit object; posed by the render requests."""
    before = set(bpy.data.objects)
    bpy.ops.wm.stl_import(filepath=path)
    ob = [o for o in bpy.data.objects if o not in before][0]
    ob.name = f"grip_{k}"
    mat = bpy.data.materials.new(f"grip_mat_{k}")
    mat.use_nodes = True
    bsdf = mat.node_tree.nodes.get("Principled BSDF")
    bsdf.inputs["Base Color"].default_value = list(rgba[:3]) + [1.0]
    bsdf.inputs["Roughness"].default_value = 0.55
    ob.data.materials.clear()
    ob.data.materials.append(mat)
    ob.hide_render = True
    return ob


def plain(d):
    return json.loads(json.dumps(d, default=lambda x: x.tolist() if hasattr(x, "tolist") else float(x)))


def main():
    NS["enable_gpu"]()
    STATE["lib"] = NS["load_meshlibs"]([f"web{k}={d}" for k, d in enumerate(A.lib)])
    NS["sample_camera"] = sample_camera
    lis = Listener(("127.0.0.1", L_ARGS.port), authkey=b"loop")
    print("LOOP_SCENE_READY", L_ARGS.port, flush=True)
    conn = lis.accept()
    while True:
        req = conn.recv()
        op = req.get("op")
        try:
            if op == "quit":
                conn.send({"ok": True})
                break
            if op == "scene":
                conn.send(plain(scene(req)))
            elif op == "render":
                conn.send(plain(render(req)))
            elif op == "put":
                STATE["target"].matrix_world = Matrix(np.asarray(req["T"], float).tolist())
                conn.send({"ok": True})
            else:
                conn.send({"ok": False, "why": f"unknown op {op}"})
        except Exception as e:  # noqa: BLE001
            import traceback
            traceback.print_exc()
            conn.send({"ok": False, "why": repr(e)})


main()
