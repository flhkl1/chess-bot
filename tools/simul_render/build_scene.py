"""Blender scene for the simul-rail visualisation (rendered DESIGN VISUALISATION, not real footage).

    blender -b -P build_scene.py -- CONFIG.json

CONFIG keys: repo (worktree with hardware/ and the STLs), sim (dir with the per-board sim exports from sim_export.py),
mode ("still" | "anim" | "blend"), out (png path for still, mp4 path for anim), res [w, h], samples, shot, frames [a, b],
boards (list of {x_index, name, fen, uci|null}).

Everything that moves comes from sim_export.py: per-frame poses of the MuJoCo twin (real planner output). The carriage
moves with the trapezoid profile of docs/SIMUL_RAIL.md (0.5 m/s, 1 m/s2). Nothing is hand keyframed.
"""
import sys, json, math
from pathlib import Path
import numpy as np
import bpy
from mathutils import Vector, Matrix, Quaternion

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import scene_static as S
import scene_layout as LY

cfg = json.loads(Path(sys.argv[sys.argv.index("--") + 1]).read_text())
REPO = Path(cfg["repo"])
SIM = Path(cfg["sim"])
STL = REPO / "hardware/simul_rail/stl"
FPS = 25
J = json.loads((REPO / "hardware/simul_rail/layout_one_row_two_tables.json").read_text())
NB = 8
XB = [x * 0.001 for x in J["stops"]]
YC = J["beam"]["y_centre"] * 0.001          # pan axis y
Z0 = J["heights_z"]["table_top"] * 0.001  # sim z = 0: the table top the boards stand on


def clear():
    bpy.ops.wm.read_factory_settings(use_empty=True)


# ---- sim data -------------------------------------------------------------------------------------------------------
class Sim:
    def __init__(self, name):
        self.j = json.loads((SIM / f"{name}.json").read_text())
        z = np.load(SIM / f"{name}.npz")
        self.P, self.R = z["P"], z["R"]
        self.n = self.P.shape[0]
        self.geoms = self.j["geoms"]
        self.dt = self.j.get("frame_dt", 0.04)


_mesh_cache = {}


def mesh_data(name):
    if name in _mesh_cache:
        return _mesh_cache[name]
    z = np.load(SIM / "meshes" / f"{name}.npz")
    me = bpy.data.meshes.new(name)
    v, f = z["v"].astype(float), z["f"].astype(int)
    me.from_pydata(v.tolist(), [], f.tolist())
    me.update()
    for p in me.polygons:
        p.use_smooth = True
    _mesh_cache[name] = me
    return me


# MuJoCo geom types: 0 plane 1 hfield 2 sphere 3 capsule 4 ellipsoid 5 cylinder 6 box 7 mesh
def make_geom_obj(g, name, M, material):
    t, s = g["type"], g["size"]
    if t == 7:
        o = bpy.data.objects.new(name, mesh_data(g["mesh"]))
    elif t == 6:
        o = S.box(name, (2 * s[0], 2 * s[1], 2 * s[2]), (0, 0, 0), material, bevel=0.0006)
        o.data.materials.clear(); o.data.materials.append(material)
        return o
    elif t == 5:
        o = S.cyl(name, s[0], 2 * s[1], (0, 0, 0), material)
        return o
    elif t == 3:                                              # capsule: cylinder along z + two sphere caps
        bpy.ops.mesh.primitive_uv_sphere_add(radius=s[0], segments=24, ring_count=12)
        o = bpy.context.active_object; o.name = name
        o.scale = (1, 1, 1 + s[1] / s[0] if s[0] else 1)
        bpy.ops.object.shade_smooth()
    elif t == 2:
        bpy.ops.mesh.primitive_uv_sphere_add(radius=s[0], segments=24, ring_count=12)
        o = bpy.context.active_object; o.name = name
    else:
        return None
    if o.users_collection == ():
        bpy.context.scene.collection.objects.link(o)
    o.data.materials.clear(); o.data.materials.append(material)
    return o


def piece_material(body):
    # body "w_P_3": wood white / black; boxwood and ebonised
    w = body.startswith("w_")
    return S.mat("piece_w" if w else "piece_b",
                 (0.92, 0.80, 0.58, 1) if w else (0.10, 0.065, 0.05, 1), 0.0, 0.32 if w else 0.28, coat=0.35)


class Actor:
    """Objects of one sim export placed under a parent empty and posed by frame index."""
    def __init__(self, sim, parent, M, include):
        self.sim, self.objs = sim, []
        for i, g in enumerate(sim.geoms):
            if not include(g):
                continue
            body = g["body"]
            if body.startswith("r0_") or g["name"].startswith("r0_"):
                col = g["rgba"]
                material = S.mat("arm_" + "%02x%02x%02x" % tuple(int(255 * c) for c in col[:3]), tuple(col[:3]) + (1,), 0.0, 0.4, coat=0.1,
                                 bump=(900, 0.02))
            elif body[:2] in ("w_", "b_"):
                material = piece_material(body)
            else:
                material = M["pla_white"]
            o = make_geom_obj(g, f"{body}:{g['name']}:{i}", M, material)
            if o is None:
                continue
            if o.name not in bpy.context.scene.collection.objects:
                try:
                    bpy.context.scene.collection.objects.link(o)
                except RuntimeError:
                    pass
            o.parent = parent
            o.rotation_mode = "QUATERNION"
            self.objs.append((i, o, body))

    def pose(self, f):
        f = int(min(max(f, 0), self.sim.n - 1))
        for k, (i, o, _b) in enumerate(self.objs):
            R = Matrix(self.sim.R[f, i].reshape(3, 3).astype(float).tolist())
            o.location = self.sim.P[f, i].astype(float).tolist()
            o.rotation_quaternion = R.to_quaternion()

    def hide(self, h):
        for _i, o, _b in self.objs:
            o.hide_render = h; o.hide_viewport = h


# ---- boards ---------------------------------------------------------------------------------------------------------
def board_object(sim, parent, M):
    j = sim.j
    sq, brd, th = j["squares"], j["border"], j["board_thick"]
    s = j["layout"]["square"]
    cx, cy = j["layout"]["center"]
    half = 4 * s + brd
    root = bpy.data.objects.new("board", None); bpy.context.scene.collection.objects.link(root)
    root.parent = parent
    S.box("slab", (2 * half, 2 * half, th), (cx, cy, th / 2), S.mat("board_edge", (0.12, 0.10, 0.08, 1), 0, 0.5), bevel=0.0015, parent=root)
    light = S.mat("sq_light", (0.90, 0.86, 0.70, 1), 0, 0.55, bump=(500, 0.01))
    dark = S.mat("sq_dark", (0.20, 0.38, 0.24, 1), 0, 0.55, bump=(500, 0.01))
    for name, (x, y) in sq.items():
        f, r = ord(name[0]) - 97, int(name[1]) - 1
        S.box(f"sq_{name}", (s, s, 0.0006), (x, y, th + 0.0003), light if (f + r) % 2 else dark, bevel=0.0, parent=root)
    return root


# ---- carriage motion ------------------------------------------------------------------------------------------------
def trapezoid(d, vmax=0.5, a=1.0):
    """time and position profile for a hop of length d (m): returns (T, fn(t) -> distance covered)."""
    d = abs(d)
    ta = vmax / a
    if d >= vmax * ta:
        tc = (d - vmax * ta) / vmax
        T = 2 * ta + tc
        def pos(t):
            if t <= 0: return 0.0
            if t < ta: return 0.5 * a * t * t
            if t < ta + tc: return 0.5 * a * ta * ta + vmax * (t - ta)
            if t < T: return d - 0.5 * a * (T - t) ** 2
            return d
    else:
        ta = math.sqrt(d / a); T = 2 * ta
        def pos(t):
            if t <= 0: return 0.0
            if t < ta: return 0.5 * a * t * t
            if t < T: return d - 0.5 * a * (T - t) ** 2
            return d
    return T, pos


def smooth(u):
    u = min(max(u, 0.0), 1.0)
    return u * u * (3 - 2 * u)


# ---- scene ----------------------------------------------------------------------------------------------------------
def world_and_lights(shot):
    sc = bpy.context.scene
    w = bpy.data.worlds.new("w"); sc.world = w; w.use_nodes = True
    nt = w.node_tree
    for n in list(nt.nodes):
        if n.name not in ("World Output",):
            nt.nodes.remove(n)
    bg = nt.nodes.new("ShaderNodeBackground")
    env = nt.nodes.new("ShaderNodeTexEnvironment")
    env.image = bpy.data.images.load(str(Path(bpy.utils.resource_path("LOCAL")) / "datafiles/studiolights/world/interior.exr"))
    mp = nt.nodes.new("ShaderNodeMapping"); mp.inputs["Rotation"].default_value[2] = math.radians(cfg.get("env_rot", 40))
    tc = nt.nodes.new("ShaderNodeTexCoord")
    nt.links.new(tc.outputs["Generated"], mp.inputs["Vector"]); nt.links.new(mp.outputs["Vector"], env.inputs["Vector"])
    nt.links.new(env.outputs["Color"], bg.inputs["Color"]); bg.inputs["Strength"].default_value = cfg.get("env_strength", 0.9)
    nt.links.new(bg.outputs["Background"], nt.nodes["World Output"].inputs["Surface"])

    def area(name, loc, target, size, energy, color=(1, 1, 1)):
        ld = bpy.data.lights.new(name, "AREA"); ld.energy = energy; ld.size = size; ld.color = color
        o = bpy.data.objects.new(name, ld); sc.collection.objects.link(o); o.location = loc
        d = (Vector(target) - Vector(loc)); o.rotation_euler = d.to_track_quat("-Z", "Y").to_euler()
        return o
    area("key", (1.2, -2.6, 2.8), (2.4, 0.3, 0.8), 3.0, 900, (1.0, 0.95, 0.88))
    area("fill", (5.5, -1.8, 2.0), (2.4, 0.3, 0.8), 3.0, 350, (0.85, 0.92, 1.0))
    area("rim", (2.4, 2.6, 2.2), (2.4, 0.3, 0.8), 3.0, 500, (1.0, 0.97, 0.92))
    return sc


def floor_room(M):
    S.box("floor", (16, 10, 0.05), (2.44, 0.38, -0.025), M["floor"], bevel=0)


def build_world():
    clear()
    M = S.materials()
    floor_room(M)
    LY.build_rig(J, M, STL)
    car = bpy.data.objects.new("carriage", None); bpy.context.scene.collection.objects.link(car)
    car["z0"] = Z0
    LY.build_carriage(J, M, car, STL)
    return M, car


def apply_shot(cam, tgt, t, shot, car_x):
    """Camera path functions (eye, target) for a shot at time t seconds."""
    sh = cfg["shots"][shot]
    eye = np.array(sh["eye"], float); tg = np.array(sh["target"], float)
    if "eye_end" in sh:
        u = smooth(t / sh["duration"]) if sh.get("duration") else 0.0
        eye = eye + (np.array(sh["eye_end"], float) - eye) * u
        tg = tg + (np.array(sh["target_end"], float) - tg) * u
    if sh.get("follow"):
        tg = tg + np.array([car_x * sh["follow"], 0, 0]); eye = eye + np.array([car_x * sh["follow"], 0, 0])
    cam.location = eye.tolist(); tgt.location = tg.tolist()


def setup_render(sc, res, samples, still=True):
    sc.render.engine = "CYCLES"
    pref = bpy.context.preferences.addons["cycles"].preferences
    for dev_type in ("OPTIX", "CUDA"):
        try:
            pref.compute_device_type = dev_type; pref.get_devices()
            if any(d.type == dev_type for d in pref.devices):
                for d in pref.devices:
                    d.use = d.type == dev_type
                sc.cycles.device = "GPU"; break
        except Exception:
            continue
    sc.cycles.samples = samples
    sc.cycles.use_denoising = True
    sc.cycles.denoiser = "OPENIMAGEDENOISE" if cfg.get("oidn") else "OPTIX"
    sc.cycles.max_bounces = 8
    sc.cycles.use_adaptive_sampling = True; sc.cycles.adaptive_threshold = 0.02
    sc.cycles.sample_clamp_indirect = 8
    sc.render.resolution_x, sc.render.resolution_y = res; sc.render.resolution_percentage = 100
    sc.render.use_persistent_data = True
    sc.render.fps = FPS
    sc.view_settings.view_transform = "AgX"; sc.view_settings.look = "AgX - Punchy"
    sc.cycles.tile_size = 2048 if hasattr(sc.cycles, "tile_size") else 0


def main():
    M, car = build_world()
    sc = world_and_lights(cfg.get("shot", "hero"))
    # boards and sims
    sims, boards = {}, []
    arm_sim = None
    for k, b in enumerate(cfg["boards"]):
        sim = Sim(b["name"]); sims[k] = sim
        fr = bpy.data.objects.new(f"stop{k}", None); sc.collection.objects.link(fr); fr.location = (XB[k], YC, Z0)
        board_object(sim, fr, M)
        act = Actor(sim, fr, M, lambda g: g["body"][:2] in ("w_", "b_") and g["type"] == 7 and g["group"] == 0)
        boards.append((fr, act))
    # one arm: geoms of the first move sim define the object set; poses come from whichever sim is active
    armsim = sims[next(k for k, b in enumerate(cfg["boards"]) if b.get("uci"))]
    arm = Actor(armsim, car, M, lambda g: g["body"].startswith("r0_") and g["group"] in (1, 2))
    arm.arm_parent_z = S.Z_BASE
    # camera
    cam_d = bpy.data.cameras.new("cam"); cam = bpy.data.objects.new("cam", cam_d); sc.collection.objects.link(cam)
    tgt = bpy.data.objects.new("camtgt", None); sc.collection.objects.link(tgt)
    tc = cam.constraints.new("TRACK_TO"); tc.target = tgt; tc.track_axis = "TRACK_NEGATIVE_Z"; tc.up_axis = "UP_Y"
    cam_d.lens = cfg.get("lens", 35); cam_d.sensor_width = 36
    cam_d.dof.use_dof = cfg.get("dof", True); cam_d.dof.focus_object = tgt; cam_d.dof.aperture_fstop = cfg.get("fstop", 4.0)
    sc.camera = cam
    setup_render(sc, cfg["res"], cfg["samples"])
    json.dump(dict(ok=True), open(str(Path(cfg.get("out", "/tmp/x")).with_suffix(".built")), "w"))

    # timeline: list of (kind, ...) in seconds of video; built from the config
    tl = cfg["timeline"]                                  # [{"stop": k, "ply": k or null, "hop_from": j, "video_s": 8}, ...]
    segs, t = [], 0.0
    cur = cfg.get("start_stop", 0)
    for e in tl:
        if e["stop"] != cur:
            T, pos = trapezoid(abs(XB[e["stop"]] - XB[cur]))
            segs.append(dict(kind="hop", t0=t, T=T, x0=XB[cur], x1=XB[e["stop"]], pos=pos, stop=e["stop"], fromstop=cur))
            t += T + e.get("settle", 0.6); cur = e["stop"]
        if e.get("ply") is not None:
            sim = sims[e["ply"]]
            segs.append(dict(kind="ply", t0=t, T=e["video_s"], k=e["ply"], x=XB[e["stop"]], sim=sim))
            t += e["video_s"] + e.get("hold", 0.8)
        else:
            t += e.get("video_s", 1.0)
    total = t
    ply_state = {s["k"]: s for s in segs if s["kind"] == "ply"}

    def state_at(tt):
        """carriage x, which ply is active and its frame, per board frame index."""
        x = XB[cfg.get("start_stop", 0)]
        for s in segs:
            if s["kind"] == "hop":
                if tt >= s["t0"] + s["T"]: x = s["x1"]
                elif tt >= s["t0"]: x = s["x0"] + math.copysign(s["pos"](tt - s["t0"]), s["x1"] - s["x0"])
        pf = {}; active = None
        for s in segs:
            if s["kind"] == "ply":
                n = s["sim"].n
                u = (tt - s["t0"]) / s["T"]
                pf[s["k"]] = int(min(max(u, 0), 1) * (n - 1))
                if 0 <= u <= 1: active = s
        return x, pf, active

    def frame_apply(tt, shot):
        x, pf, active = state_at(tt)
        car.location = (x, YC, Z0)
        for k, (fr, act) in enumerate(boards):
            act.pose(pf.get(k, 0))
        # arm: pose of the sim whose ply has begun most recently (frame 0 = home pose otherwise)
        cur_s = None
        for s in segs:
            if s["kind"] == "ply" and tt >= s["t0"]: cur_s = s
        if cur_s is None:
            cur_s = next(s for s in segs if s["kind"] == "ply")
        arm.sim = cur_s["sim"]
        f = pf.get(cur_s["k"], 0)
        # the arm's sim frame is the stop frame of that board: its pan axis sits on the plate at z = arm_raise
        arm.pose(f)
        apply_shot(cam, tgt, tt - cfg.get("shot_t0", 0), shot, x)

    mode = cfg["mode"]
    shot = cfg.get("shot", "hero")
    if mode == "still":
        frame_apply(cfg["t"], shot)
        sc.render.filepath = cfg["out"]; sc.render.image_settings.file_format = "PNG"
        bpy.ops.render.render(write_still=True)
    elif mode == "anim":
        a, b = cfg["frames"]
        sc.render.image_settings.file_format = "FFMPEG"
        sc.render.ffmpeg.format = "MPEG4"; sc.render.ffmpeg.codec = "H264"
        sc.render.ffmpeg.constant_rate_factor = "HIGH"; sc.render.ffmpeg.ffmpeg_preset = "GOOD"
        sc.render.ffmpeg.gopsize = 25
        sc.render.filepath = cfg["out"]
        sc.frame_start, sc.frame_end = a, b
        shot_of = cfg.get("shot_schedule")
        def handler(scene, *_):
            tt = scene.frame_current / FPS
            sname = shot
            if shot_of:
                for t0, nm in shot_of:
                    if tt >= t0: sname = nm
                cfg["shot_t0"] = max(t0 for t0, nm in shot_of if tt >= t0)
            frame_apply(tt, sname)
        bpy.app.handlers.frame_change_pre.append(handler)
        bpy.ops.render.render(animation=True)
    elif mode == "blend":
        frame_apply(cfg.get("t", 0), shot)
        bpy.ops.wm.save_as_mainfile(filepath=cfg["out"])
    print("TOTAL_S", total)


main()
