"""Blender scene for the simul-rail visualisation, all three variants (R, B, B-). RENDERED DESIGN VISUALISATION, not real footage.

    blender -b -P build_scene2.py -- CONFIG.json

CONFIG: repo, sim (dir of sim_export2 outputs), variant ("R"|"B"|"Bminus"), mode ("still"|"anim"|"blend"), out, res [w,h],
samples, boards [{index, sim}], plies [{board, stop, speed}] (order of play), hop_scale, start_stop, shots {...}, shot,
t (still time, s), frames [a, b], shot_schedule [[t0, shot], ...].
All arm, piece and clock-button motion is the planner's (sim_export2.py); the carriage follows the 0.5 m/s, 1 m/s2
trapezoid of docs/SIMUL_RAIL.md (optionally time-compressed by hop_scale, which the overlay states). Nothing is hand keyframed.
"""
import sys, json, math
from pathlib import Path
import numpy as np
import bpy
from mathutils import Vector, Matrix

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import scene_static as S
import scene_layout as LY

cfg = json.loads(Path(sys.argv[sys.argv.index("--") + 1]).read_text())
REPO, SIM = Path(cfg["repo"]), Path(cfg["sim"])
STL = REPO / "hardware/simul_rail/stl"
VAR = cfg["variant"]
FILES = {"BwoodLean": "layout_Bwood_lean.json", "Bwood": "layout_Bwood.json", "R": "layout_R_one_row.json", "B": "layout_B_two_rows.json", "Bminus": "layout_Bminus_two_rows_one_rail.json"}
import rigjson
J = rigjson.load(REPO / "hardware/simul_rail" / FILES[VAR], cfg.get("base_mm"))
FPS = 25
ZT = J["heights_z"]["table_top"] * 0.001
STOPS = J.get("carriage_stops")
import scene_bwood as SB


def clear():
    bpy.ops.wm.read_factory_settings(use_empty=True)


# ---- sim data ---------------------------------------------------------------------------------------------------------
class Sim:
    def __init__(self, name):
        self.name = name
        self.j = json.loads((SIM / f"{name}.json").read_text())
        z = np.load(SIM / f"{name}.npz")
        self.P, self.R = z["P"], z["R"]
        self.rail = z["rail"] if "rail" in z.files else None      # carriage coordinate per frame (rail-aware planner exports), metres from the start x
        self.n = self.P.shape[0]
        self.geoms = self.j["geoms"]
        self.dt = self.j.get("frame_dt") or 0.04
        self.ok = self.j.get("ok", True)

    def pick(self, pred):
        return [i for i, g in enumerate(self.geoms) if pred(g)]


_mesh_cache = {}


def mesh_data(name):
    if name in _mesh_cache:
        return _mesh_cache[name]
    z = np.load(SIM / "meshes" / f"{name}.npz")
    me = bpy.data.meshes.new(name)
    me.from_pydata(z["v"].astype(float).tolist(), [], z["f"].astype(int).tolist())
    me.update()
    for p in me.polygons:
        p.use_smooth = True
    _mesh_cache[name] = me
    return me


def is_piece(g): return g["body"][:2] in ("w_", "b_") and g["type"] == 7 and g["group"] == 0
def is_arm(g): return g["body"].startswith("r0_") and g["group"] in (1, 2)
def is_btn(g): return g["body"].startswith("btn") and g["type"] == 6


def arm_material(g):
    """Matches the official SO-101 look (reference render): warm white matte PLA links and jaws, near-black matte STS3215 servo bodies."""
    nm = (g["mesh"] or g["name"]).lower()
    if "sts3215" in nm:
        return S.mat("servo", (0.012, 0.012, 0.014, 1), 0.0, 0.52, coat=0.03)
    if g["name"].startswith("r0_wristmount"):                  # Jack's wrist-camera housing and bracket: white, as on his rig
        return S.mat("housing", (0.90, 0.89, 0.86, 1), 0.0, 0.5, coat=0.05)
    return S.mat("arm_pla", (0.86, 0.84, 0.78, 1), 0.0, 0.62, bump=(900, 0.008), sss=0.06)


def piece_material(body):
    w = body.startswith("w_")
    return S.mat("piece_w" if w else "piece_b", (0.93, 0.80, 0.58, 1) if w else (0.03, 0.022, 0.018, 1), 0.0, 0.30 if w else 0.20, coat=0.5)


def make_obj(g, name, material):
    t, s = g["type"], g["size"]
    if t == 7:
        if "springkit" in (g["mesh"] or ""):
            return None                                     # world-frame spring-kit helper meshes: not part of the arm hardware shown
        me = mesh_data(g["mesh"])
        if not me.materials:
            me.materials.append(material)
        o = bpy.data.objects.new(name, me)
        bpy.context.scene.collection.objects.link(o)
        o.material_slots[0].link = "OBJECT"
        o.material_slots[0].material = material            # shared mesh data, per-object material (white vs black pieces)
        return o
    if t == 6:
        return S.box(name, (2 * s[0], 2 * s[1], 2 * s[2]), (0, 0, 0), material, bevel=0.0005)
    if t == 3:
        bpy.ops.mesh.primitive_uv_sphere_add(radius=s[0], segments=24, ring_count=12)
        o = bpy.context.active_object; o.name = name
        bm_ = o.data
        for v in bm_.vertices:                     # capsule: stretch the sphere's halves apart by the half length
            v.co.z += math.copysign(s[1], v.co.z) if abs(v.co.z) > 1e-9 else 0.0
        o.data.materials.append(material)
        bpy.ops.object.shade_smooth()
        return o
    return None


def wrist_visual(box_obj, g):
    """Jack's wrist camera: the box is only the (conservative) collision envelope and stays invisible; draw what the real object is,
    a thin white square plate (about 38 x 43 mm) with a black lens barrel on it. Box local axes = camera axes (x right, y down, z out of the lens);
    the box spans x -16..36, y -33..25, z -26..6 mm around the camera centre, so the camera centre sits at local (-10, +4, +10) mm."""
    box_obj.hide_render = True
    white = S.mat("housing", (0.90, 0.89, 0.86, 1), 0.0, 0.5, coat=0.05)
    black = S.mat("lens_black", (0.01, 0.01, 0.012, 1), 0.0, 0.3, coat=0.3)
    cx, cy = -0.010, 0.004
    S.box("wrist_plate", (0.038, 0.043, 0.002), (cx, cy, -0.004), white, bevel=0.0004, parent=box_obj)
    S.cyl("wrist_lens", 0.0065, 0.016, (cx, cy, 0.006), black, seg=32, bevel=0.0004, parent=box_obj)
    S.cyl("wrist_lens_glass", 0.0045, 0.0008, (cx, cy, 0.0142), S.mat("lens_glass", (0.02, 0.03, 0.05, 1), 0.0, 0.05), seg=32, bevel=0, parent=box_obj)


class Actor:
    def __init__(self, sim, parent, pred, material_of, index_ok=None):
        self.sim, self.parent = sim, parent
        self.idx = [i for i in sim.pick(pred) if index_ok is None or index_ok(i)]
        self.objs = []
        for j, i in enumerate(self.idx):
            g = sim.geoms[i]
            o = make_obj(g, f"{g['body']}:{g['name']}", material_of(g))
            if o is None:
                continue
            o.parent = parent
            o.rotation_mode = "QUATERNION"
            if g["name"].endswith("wristmount_0") and g["type"] == 6:
                wrist_visual(o, g)
            self.objs.append((j, o))

    def pose(self, f, sim=None):
        sim = sim or self.sim
        idx = self.idx if sim is self.sim else sim.pick(self.pred) if hasattr(self, "pred") else self.idx
        f = int(min(max(f, 0), sim.n - 1))
        if getattr(self, "_last_f", None) == f:
            return                                               # nothing moved since the last call
        self._last_f = f
        prev = sim.P[self._prev_f] if getattr(self, "_prev_f", None) is not None else None
        for j, o in self.objs:
            i = idx[j]
            if prev is not None and np.array_equal(sim.P[f, i], prev[i]) and np.array_equal(sim.R[self._prev_f, i], sim.R[f, i]):
                continue                                         # this geom did not move between the two frames
            o.location = sim.P[f, i].astype(float).tolist()
            o.rotation_quaternion = Matrix(sim.R[f, i].reshape(3, 3).astype(float).tolist()).to_quaternion()
        self._prev_f = f


# ---- boards -------------------------------------------------------------------------------------------------------------
def board_object(sim, world, M, name):
    j = sim.j
    s, brd, th = j.get("square", 0.057), j["border"], j["board_thick"]
    cx, cy = j["board_center"]
    half = 4 * s + brd
    S.box(name + "_slab", (2 * half, 2 * half, th), (cx, cy, th / 2), S.mat("board_edge", (0.10, 0.09, 0.08, 1), 0, 0.5), bevel=0.0012, parent=world)
    light = S.mat("sq_light", (0.90, 0.86, 0.70, 1), 0, 0.55, bump=(500, 0.01))
    dark = S.mat("sq_dark", (0.20, 0.38, 0.24, 1), 0, 0.55, bump=(500, 0.01))
    for nm, (x, y) in j["squares"].items():
        f, r = ord(nm[0]) - 97, int(nm[1]) - 1
        S.box(f"{name}_{nm}", (s, s, 0.0006), (x, y, th + 0.0003), light if (f + r) % 2 else dark, bevel=0.0, parent=world)


# ---- motion ---------------------------------------------------------------------------------------------------------------
def trapezoid(d, vmax=0.5, a=1.0):
    d = abs(d); ta = vmax / a
    if d >= vmax * ta:
        tc = (d - vmax * ta) / vmax; T = 2 * ta + tc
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


# ---- scene ---------------------------------------------------------------------------------------------------------------
def lights_world():
    sc = bpy.context.scene
    w = bpy.data.worlds.new("w"); sc.world = w; w.use_nodes = True
    nt = w.node_tree
    for n in list(nt.nodes):
        if n.name != "World Output":
            nt.nodes.remove(n)
    bg = nt.nodes.new("ShaderNodeBackground"); env = nt.nodes.new("ShaderNodeTexEnvironment")
    env.image = bpy.data.images.load(str(Path(bpy.utils.resource_path("LOCAL")) / "datafiles/studiolights/world/interior.exr"))
    mp = nt.nodes.new("ShaderNodeMapping"); mp.inputs["Rotation"].default_value[2] = math.radians(cfg.get("env_rot", 40))
    tc = nt.nodes.new("ShaderNodeTexCoord")
    nt.links.new(tc.outputs["Generated"], mp.inputs["Vector"]); nt.links.new(mp.outputs["Vector"], env.inputs["Vector"])
    warm = nt.nodes.new("ShaderNodeMix"); warm.data_type = "RGBA"; warm.blend_type = "MULTIPLY"
    warm.inputs["Factor"].default_value = 1.0; warm.inputs["B"].default_value = (1.0, 0.86, 0.70, 1.0)     # warm interior
    nt.links.new(env.outputs["Color"], warm.inputs["A"]); nt.links.new(warm.outputs["Result"], bg.inputs["Color"])
    bg.inputs["Strength"].default_value = cfg.get("env_strength", 1.1)
    nt.links.new(bg.outputs["Background"], nt.nodes["World Output"].inputs["Surface"])
    cx, cy = cfg.get("scene_center", [2.4, 0.4])
    def area(name, loc, size, energy, color):
        ld = bpy.data.lights.new(name, "AREA"); ld.energy = energy; ld.size = size; ld.color = color
        o = bpy.data.objects.new(name, ld); sc.collection.objects.link(o); o.location = loc
        o.rotation_euler = (Vector((cx, cy, 0.8)) - Vector(loc)).to_track_quat("-Z", "Y").to_euler()
    k = cfg.get("light_scale", 1.0)
    area("key", (cx - 1.0, cy - 3.0, 3.0), 3.0, 1000 * k, (1.0, 0.82, 0.62))
    area("fill", (cx + 3.0, cy - 2.0, 2.2), 3.0, 350 * k, (0.85, 0.92, 1.0))
    area("rim", (cx, cy + 3.0, 2.4), 3.0, 600 * k, (1.0, 0.88, 0.7))


def setup_eevee(sc):
    """Fast path: EEVEE Next with soft shadows, raytraced reflections / GI approximation and ambient occlusion, TAA sampling."""
    sc.render.engine = "BLENDER_EEVEE_NEXT"
    e = sc.eevee
    e.taa_render_samples = cfg.get("taa", 24)
    e.use_shadows = True
    e.use_raytracing = bool(cfg.get("ee_rt", False))             # fast preset: no raytracing / SSR
    try:
        e.fast_gi_method = "AMBIENT_OCCLUSION_ONLY"; e.fast_gi_distance = 0.25
    except Exception:
        pass
    try:
        e.use_volumetric_shadows = False
        e.shadow_ray_count = 1; e.shadow_step_count = 6
    except Exception:
        pass
    sc.render.use_motion_blur = False
    ls = cfg.get("ee_light_shadows")
    if ls:                                                       # e.g. [true, false, false]: only the key light casts (soft) shadows
        for L_, s_ in zip([o for o in bpy.data.objects if o.type == "LIGHT"], ls):
            L_.data.use_shadow = bool(s_)
    sc.render.resolution_x, sc.render.resolution_y = cfg["res"]; sc.render.resolution_percentage = 100
    sc.render.fps = FPS
    sc.view_settings.view_transform = "AgX"; sc.view_settings.look = "AgX - Punchy"
    sc.render.film_transparent = False


def setup_render(sc):
    if cfg.get("eevee"):
        return setup_eevee(sc)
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
    if cfg.get("cpu"):
        sc.cycles.device = "CPU"
        sc.render.threads_mode = "FIXED"; sc.render.threads = cfg.get("threads", 4)
        cfg["oidn"] = True
    sc.cycles.samples = cfg["samples"]
    sc.cycles.use_denoising = True
    sc.cycles.denoiser = "OPENIMAGEDENOISE" if cfg.get("oidn") else "OPTIX"
    sc.cycles.use_adaptive_sampling = True; sc.cycles.adaptive_threshold = 0.02
    sc.cycles.max_bounces = 8; sc.cycles.sample_clamp_indirect = 3; sc.cycles.sample_clamp_direct = 10
    sc.cycles.caustics_reflective = False; sc.cycles.caustics_refractive = False      # polished rails and clamps otherwise sparkle (fireflies)
    sc.render.resolution_x, sc.render.resolution_y = cfg["res"]; sc.render.resolution_percentage = 100
    sc.render.use_persistent_data = True; sc.render.fps = FPS
    sc.view_settings.view_transform = "AgX"; sc.view_settings.look = "AgX - Punchy"


def main():
    clear()
    M = S.materials()
    S.box("floor", (40, 40, 0.05), (cfg.get("floor_center", [2.4, 0.4])[0], cfg.get("floor_center", [2.4, 0.4])[1], -0.025), M["floor"], bevel=0)
    car = bpy.data.objects.new("carriage", None); bpy.context.scene.collection.objects.link(car)
    if VAR.startswith("Bwood"):
        rig = SB.build_rig(J, M, STL)
        SB.build_carriage(J, M, car, STL)
        ypan = 0.6096
    else:
        rig = LY.build_rig(J, M, STL, VAR)
        LY.build_carriage(J, M, car, STL, VAR)
        ypan = (J["carriage"].get("pan_axis", [0, J["carriage"].get("belt_y", 762.0)])[1]) * 0.001
    car_y = ypan
    chain = LY.Chain(rig["chain"], M) if not VAR.startswith("Bwood") else None
    world = bpy.data.objects.new("world", None); bpy.context.scene.collection.objects.link(world); world.location = (0, 0, ZT)
    sc = bpy.context.scene
    lights_world()
    # boards, pieces, clock buttons
    sims, boards = {}, []
    btn_mat = S.mat("btn", (0.85, 0.12, 0.08, 1), 0, 0.4)
    for k, b in enumerate(cfg["boards"]):
        sim = Sim(b["sim"]); sims[b["sim"]] = sim
        if VAR.startswith("Bwood"):
            SB.board_bwood(sim, world, J["boards"][sim.j["spec"]["board"]], f"bd{k}")
        else:
            board_object(sim, world, M, f"bd{k}")
        cx0, cy0 = sim.j["board_center"]; hb = 4 * sim.j.get("square", 0.057) + sim.j["border"] + 0.02
        on_board = lambda i, sim=sim, cx0=cx0, cy0=cy0, hb=hb: abs(sim.P[0, i, 0] - cx0) < hb and abs(sim.P[0, i, 1] - cy0) < hb   # drop the tray / spare pieces
        pcs = Actor(sim, world, is_piece, lambda g: piece_material(g["body"]), index_ok=on_board)
        btn = Actor(sim, world, is_btn, lambda g: btn_mat)
        boards.append(dict(sim=sim, pcs=pcs, btn=btn))
    plies = []
    for p in cfg["plies"]:
        b = boards[p["board"]]
        x = (p["x_mm"] * 0.001) if "x_mm" in p else (STOPS[p["stop"]]["x"] * 0.001 if STOPS else J["boards"][b["sim"].j["spec"]["board"]]["centre_x"] * 0.001)
        plies.append(dict(b=p["board"], sim=b["sim"], x=x, speed=p.get("speed", 1.0), hold=p.get("hold", 0.6)))
    arm_sim = plies[0]["sim"]
    arm = Actor(arm_sim, world, is_arm, arm_material)
    arm.pred = is_arm
    # camera
    cd = bpy.data.cameras.new("cam"); cam = bpy.data.objects.new("cam", cd); sc.collection.objects.link(cam)
    tgt = bpy.data.objects.new("camtgt", None); sc.collection.objects.link(tgt)
    tc = cam.constraints.new("TRACK_TO"); tc.target = tgt; tc.track_axis = "TRACK_NEGATIVE_Z"; tc.up_axis = "UP_Y"
    cd.sensor_width = 36
    cd.dof.use_dof = cfg.get("dof", True); cd.dof.focus_object = tgt; cd.dof.aperture_fstop = cfg.get("fstop", 4.0)
    sc.camera = cam
    setup_render(sc)

    # timeline
    segs, t = [], 0.0
    cur_x = plies[0]["x"]
    hop_scale = cfg.get("hop_scale", 1.0)
    for k, p in enumerate(plies):
        if abs(p["x"] - cur_x) > 1e-6:
            T, pos = trapezoid(p["x"] - cur_x, cfg.get("vmax", 0.5), cfg.get("amax", 1.0))   # R: stepper design 0.5 m/s, 1 m/s2; lean B-wood: STS3215 0.07 m/s, 0.4 m/s2
            T /= hop_scale
            segs.append(dict(kind="hop", t0=t, T=T, x0=cur_x, x1=p["x"], pos=pos, prev=k - 1, nxt=k)); t += T + 0.4
            cur_x = p["x"]
        dur = p["sim"].n * p["sim"].dt / p["speed"]
        segs.append(dict(kind="ply", t0=t, T=dur, k=k, p=p)); t += dur + p["hold"]
        if p["sim"].rail is not None:
            cur_x = p["x"] + float(p["sim"].rail[-1])             # the planner moved the carriage during the ply
    total = t

    def state(tt):
        x = plies[0]["x"]
        for s in segs:
            if s["kind"] == "hop":
                if tt >= s["t0"] + s["T"]: x = s["x1"]
                elif tt >= s["t0"]: x = s["x0"] + math.copysign(s["pos"]((tt - s["t0"]) * hop_scale), s["x1"] - s["x0"])
            elif s["p"]["sim"].rail is not None and tt >= s["t0"]:
                sm = s["p"]["sim"]; fr_ = int(min(max((tt - s["t0"]) / s["T"], 0.0), 1.0) * (sm.n - 1))
                x = s["p"]["x"] + float(sm.rail[fr_])               # rail-aware planner: the carriage follows the sim's slide joint
        # board frames: each board follows its ply sim during its window
        bf = {}
        for s in segs:
            if s["kind"] == "ply":
                u = (tt - s["t0"]) / s["T"]
                bf[s["p"]["b"]] = int(min(max(u, 0.0), 1.0) * (s["p"]["sim"].n - 1))
        # arm: the ply whose window has started most recently; during a hop the previous ply's last frame
        cur = None
        for s in segs:
            if s["kind"] == "ply" and tt >= s["t0"]:
                cur = s
        if cur is None:
            cur = next(s for s in segs if s["kind"] == "ply")
        f = int(min(max((tt - cur["t0"]) / cur["T"], 0.0), 1.0) * (cur["p"]["sim"].n - 1))
        # a hop that starts after `cur` ended: keep the last frame (home pose)
        return x, bf, cur, f

    cam_state = {}
    grip_obj = next((o for _j, o in arm.objs if o.name.startswith("r0_gripper:")), None)

    def shot_cam(tt, name, x, gp=(0.0, 0.0, 0.0)):
        sh = cfg["shots"][name]
        if sh.get("grip"):                                       # gripper close-up: the camera rides with the TCP region, low-pass filtered
            g = np.array(gp, float)
            e_t = g + np.array(sh["goff"], float); t_t = g + np.array(sh.get("gtoff", [0, 0, 0]), float)
            if cam_state.get("name") != name:
                cam_state.update(name=name, e=e_t, t=t_t)
            else:
                cam_state["e"] = cam_state["e"] * 0.7 + e_t * 0.3; cam_state["t"] = cam_state["t"] * 0.7 + t_t * 0.3
            cam.location = cam_state["e"].tolist(); tgt.location = cam_state["t"].tolist()
            cd.lens = sh.get("lens", 50)
            return
        cam_state["name"] = name
        u = smooth(tt / sh["duration"]) if sh.get("duration") else 0.0
        eye = np.array(sh["eye"], float); tg = np.array(sh["target"], float)
        if "eye_end" in sh:
            eye = eye + (np.array(sh["eye_end"], float) - eye) * u
            tg = tg + (np.array(sh["target_end"], float) - tg) * u
        if sh.get("follow"):
            off = np.array([x * sh["follow"], 0, 0]); eye = eye + off; tg = tg + off
        cam.location = eye.tolist(); tgt.location = tg.tolist()
        cd.lens = sh.get("lens", cfg.get("lens", 35))

    def apply(tt, shot, shot_t0=0.0):
        x, bf, cur, f = state(tt)
        car.location = (x, car_y, 0.0)
        arm.parent.location = (0, 0, ZT)
        # arm poses are world poses at the ply's stop; shift by the carriage's offset from that stop
        dx = x - cur["p"]["x"]
        if cur["p"]["sim"].rail is not None:
            dx = x - (cur["p"]["x"] + float(cur["p"]["sim"].rail[min(max(f, 0), cur["p"]["sim"].n - 1)]))    # arm poses already include the sim's carriage motion
        sim = cur["p"]["sim"]
        if not hasattr(sim, "_arm_idx"):
            sim._arm_idx = sim.pick(is_arm)
        idx = sim._arm_idx
        fr = min(max(f, 0), sim.n - 1)
        key = (id(sim), fr, round(dx, 6))
        if getattr(arm, "_key", None) != key:                    # only touch the arm when its pose changed
            arm._key = key
            for j, o in arm.objs:
                i = idx[j]
                o.location = (float(sim.P[fr, i, 0]) + dx, float(sim.P[fr, i, 1]), float(sim.P[fr, i, 2]))
                o.rotation_quaternion = Matrix(sim.R[fr, i].reshape(3, 3).astype(float).tolist()).to_quaternion()
        for k, b in enumerate(boards):
            fr = bf.get(k, 0)
            b["pcs"].pose(fr); b["btn"].pose(fr)
        if chain: chain.update(x)
        gp = (0.0, 0.0, ZT)
        if grip_obj is not None:
            gl = grip_obj.location
            gp = (gl[0], gl[1], gl[2] + ZT)
        shot_cam(tt - shot_t0, shot, x, gp)

    def bake(a, b_, sched_):
        """Record every moving object's pose frame by frame ONCE, then write fcurves: the render then runs natively with no Python per frame."""
        mov = [o for _j, o in arm.objs]
        for bd in boards:
            if len(bd["sim"].geoms) and bd["sim"].n > 1:
                mov += [o for _j, o in bd["pcs"].objs] + [o for _j, o in bd["btn"].objs]
        mov += list(chain.objs) if chain else []
        mov += [car, cam, tgt]
        chans = {}
        for o in mov:
            chans[o.name] = dict(o=o, loc=[], quat=[], eul=[])
        lens = []
        N = b_ - a + 1
        for fr in range(a, b_ + 1):
            tt = fr / FPS
            cur_ = sched_[0]
            for e_ in sched_:
                if tt >= e_[0]: cur_ = e_
            apply(tt, cur_[1], cur_[0])
            for c_ in chans.values():
                o = c_["o"]
                c_["loc"].append(tuple(o.location))
                if o.rotation_mode == "QUATERNION": c_["quat"].append(tuple(o.rotation_quaternion))
                else: c_["eul"].append(tuple(o.rotation_euler))
            lens.append(cd.lens)
        frames = np.arange(a, b_ + 1, dtype=float)
        cbs = {}
        def channelbag(idb, idtype):
            """Blender 4.4+ layered actions: one action per datablock with a slot, a layer, a keyframe strip and its channelbag."""
            key = idb.name_full
            if key not in cbs:
                act = bpy.data.actions.new(idb.name + "_bake")
                slot = act.slots.new(id_type=idtype, name=idb.name)
                strip = act.layers.new("bake").strips.new(type="KEYFRAME")
                cbs[key] = strip.channelbag(slot, ensure=True)
                if idb.animation_data is None: idb.animation_data_create()
                idb.animation_data.action = act
                idb.animation_data.action_slot = slot
            return cbs[key]
        def put(o, path, idx, vals):
            vals = np.asarray(vals, float)
            if float(vals.max() - vals.min()) < 1e-9:
                return False
            fc = channelbag(o, "OBJECT").fcurves.new(path, index=idx)
            fc.keyframe_points.add(len(vals))
            co = np.empty(2 * len(vals)); co[0::2] = frames; co[1::2] = vals
            fc.keyframe_points.foreach_set("co", co)
            for kp in fc.keyframe_points: kp.interpolation = "LINEAR"
            fc.update()
            return True
        nfc = 0
        for c_ in chans.values():
            o = c_["o"]
            L = np.array(c_["loc"])
            for k in range(3): nfc += put(o, "location", k, L[:, k])
            if c_["quat"]:
                Q = np.array(c_["quat"])
                for k in range(4): nfc += put(o, "rotation_quaternion", k, Q[:, k])
            if c_["eul"]:
                Eu = np.array(c_["eul"])
                for k in range(3): nfc += put(o, "rotation_euler", k, Eu[:, k])
        if float(max(lens) - min(lens)) > 1e-9:
            fc = channelbag(cd, "CAMERA").fcurves.new("lens", index=0)
            fc.keyframe_points.add(N); co = np.empty(2 * N); co[0::2] = frames; co[1::2] = lens
            fc.keyframe_points.foreach_set("co", co); fc.update()
        print("BAKED", len(chans), "objects,", nfc, "fcurves,", N, "frames")
        for fr_ in (a, (a + b_) // 2, b_):                         # sanity: the baked animation must actually move things
            sc.frame_set(fr_); bpy.context.view_layer.update()
            print("CHECK frame", fr_, "carriage x", round(car.location[0], 3), "camera", tuple(round(v, 2) for v in cam.location), flush=True)

    mode = cfg["mode"]
    shot = cfg.get("shot", "hero")
    if mode == "still":
        apply(cfg.get("t", 0.0), shot)
        sc.render.filepath = cfg["out"]; sc.render.image_settings.file_format = "PNG"
        bpy.ops.render.render(write_still=True)
    elif mode == "bench":
        import time
        apply(cfg.get("t", 12.0), "follow", 5.0)
        e = sc.eevee
        lights = [o for o in bpy.data.objects if o.type == "LIGHT"]
        def run(label, taa=8, shadows=True, light_shadows=(True, True, True), gi=True, frames=3):
            e.taa_render_samples = taa; e.use_shadows = shadows
            for L, s in zip(lights, light_shadows): L.data.use_shadow = s
            try: e.fast_gi_method = "AMBIENT_OCCLUSION_ONLY" if gi else "GLOBAL_ILLUMINATION"
            except Exception: pass
            ts = []
            for k in range(frames):
                sc.frame_set(1 + k)
                t0 = time.time(); bpy.ops.render.render(); ts.append(time.time() - t0)
            print("BENCH", label, "taa", taa, "per-frame s:", [round(t, 2) for t in ts], flush=True)
        run("baseline", 8)
        run("taa4", 4)
        run("taa2", 2)
        run("taa4 key-shadow-only", 4, light_shadows=(True, False, False))
        run("taa4 no-shadows", 4, shadows=False)
        run("taa1 no-shadows", 1, shadows=False)
        print("TRIS", sum(len(o.data.polygons) for o in bpy.data.objects if o.type == "MESH"), "objects", len(bpy.data.objects))
    elif mode == "blend":
        apply(cfg.get("t", 0.0), shot)
        bpy.ops.wm.save_as_mainfile(filepath=cfg["out"])
    elif mode == "anim":
        a, b = cfg["frames"]
        sc.render.image_settings.file_format = "FFMPEG"; sc.render.ffmpeg.format = "MPEG4"; sc.render.ffmpeg.codec = "H264"
        sc.render.ffmpeg.constant_rate_factor = "HIGH"; sc.render.ffmpeg.ffmpeg_preset = "GOOD"; sc.render.ffmpeg.gopsize = 25
        sc.render.filepath = cfg["out"]; sc.frame_start, sc.frame_end = a, b
        sched = cfg.get("shot_schedule", [[0.0, shot]])
        if cfg.get("bake"):
            bake(a, b, sched)                                    # no Python during the render
        else:
            def handler(scene, *_):
                tt = scene.frame_current / FPS
                cur = sched[0]
                for e in sched:
                    if tt >= e[0]: cur = e
                apply(tt, cur[1], cur[0])
            bpy.app.handlers.frame_change_pre.append(handler)
        bpy.ops.render.render(animation=True)
    print("TOTAL_S", total, "SEGS", [(s["kind"], round(s["t0"], 2), round(s["T"], 2)) for s in segs])


main()
