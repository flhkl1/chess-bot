"""IK-player game traces -> LeRobot dataset (one ply per episode), subproject "IK teaches the VLA" S0 (issue #91).

Reads `<prefix>.trace.npz` + `<prefix>_log.json` written by ik_chess (read-only; the ik_chess package is imported from
--ik-root, the chess-bot-ik worktree) and writes a LeRobot v3 dataset in the same layout as the pi0.5 pipeline's datasets
(`observation.state`/`action` in degrees, 6 joints of the arm that moved, `observation.images.overhead` and `.wrist`,
360x640, 30 fps, one task string per episode). Per-episode labels and the arbiter event list go to `meta/ply_labels.json`.

    MUJOCO_GL=osmesa chess-bot/.venv/bin/python src/ikteach/export_lerobot.py \
        --ik-root ../chess-bot-ik/ik_chess --prefix ../chess-bot-ik/results/ik_chess/az95c --out data/ikteach/az95c
"""
from __future__ import annotations

import argparse
import json
import time
import pickle
import sys
from pathlib import Path

import numpy as np

FPS = 30
T_ACC = []                    # (frames, render s in the worker, add_frame s, save_episode s=encode) per episode
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
PIECE = {"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}


def instruction(ply: dict, events: list[dict], piece_letter: str) -> str:
    """'Move the knight from g1 to f3' (+ capture / castling / promotion variants), from the ply's log entry."""
    ps = next((e for e in events if e["type"] == "ply_start"), None)
    uci = (ps or {}).get("text", "")
    src, dst = uci[:2], uci[2:4]
    kind, san = ply.get("kind", "normal"), ply.get("san", "")
    if san:                                   # the MOVING piece, from the SAN: the first grasp of a capture is the captured piece
        piece_letter = san[0] if san[0] in "KQRBN" else "P"
    name = PIECE.get(piece_letter, "piece")
    if kind == "castle":
        return "Castle " + ("queenside" if san.count("-") == 2 else "kingside")
    s = f"Move the {name} from {src} to {dst}"
    if kind == "capture":
        s = f"Capture on {dst} with the {name} from {src}"
    if "=" in san:
        s += f" and promote to a {PIECE.get(san.split('=')[1][0], 'queen')}"
    return s


ERR_THRESHOLD_MM = 10.0       # placement error above this rejects a ply (waived only for a corrected injected perturbation)
NONTARGET_GATE_MM = 0.5       # a piece not handled in the ply that moves more than this: reject
DRAG_REJECT_MM = 2.0          # a released piece that moves more than this before its next grasp: reject (0.5 to 2 mm: a logged warning only)
DRAG_WARN_MM = 0.5
FILTER_RULE = dict(placement_error_mm=ERR_THRESHOLD_MM, nontarget_moved_mm=NONTARGET_GATE_MM, drag_reject_mm=DRAG_REJECT_MM, drag_warn_mm=DRAG_WARN_MM, drag_counts="unintended drags only: (a) injected nudge and (b) the planner's own re-centring grasp of that piece are exempt",
                   rejects="planner failure, knock, state restore, arbiter 7.4 pause, any arbiter violation (warnings such as SETTLE do not reject), placement error over placement_error_mm (waived for a corrected injected perturbation), non-target displacement over nontarget_moved_mm, drag over drag_reject_mm")


def drag_mm(touch: dict | None) -> float:
    """Largest UNINTENDED drag (mm) of a released piece in the ply, from touch_games.py. Drags classed (a) an injected nudge or (b) the board
    scan's own re-centring are the recovery signal and do not count; entries without a class count as unintended."""
    return max((d[1] for d in (touch or {}).get("drag", []) if len(d) < 3 or d[2] == "c"), default=0.0)


def accept(pl: dict, violations: list[dict], perturbed: bool, corrected: bool, err_thr: float = ERR_THRESHOLD_MM, touch: dict | None = None, touch_gate: float = NONTARGET_GATE_MM) -> list[str]:
    """Why a ply must stay out of the training set ([] = accepted): planner failure, a knock, a simulator state restore, an
    arbiter 7.4 pause, any arbiter violation of the ply (rule TELEPORT included), or a placement error over `err_thr` (also
    when it is NaN). A perturbed ply that the planner then corrected keeps its (larger) placement error: it is the recovery data."""
    why = []
    if not pl.get("ok"):
        why.append("failed:" + str(pl.get("phase") or pl.get("why") or "?")[:40])
    if pl.get("knocked"):
        why.append("knock")
    if pl.get("state_restores"):
        why.append("state_restore")
    if pl.get("paused") or pl.get("n74") or pl.get("n_7_4_events"):
        why.append("arbiter_7_4")
    why += ["arbiter:" + v["rule"] for v in violations if v.get("severity", "violation") == "violation"]
    if touch is not None:                      # trace-based, valid for every pin (touch_games.py)
        if touch.get("nontarget_max_mm", 0.0) > touch_gate:
            why.append("nontarget_moved")
        if drag_mm(touch) > DRAG_REJECT_MM:
            why.append("drag")
    err = pl.get("err_mm")
    if not (err is not None and err == err and err <= err_thr) and not (perturbed and corrected and pl.get("ok")):
        why.append("placement_error")
    return why


def resample(a: np.ndarray, period_s: float, fps: int = FPS) -> np.ndarray:
    """Linear resample of a (T, D) trace sampled every `period_s` seconds to `fps` (the renderer does the same to qpos)."""
    T = len(a)
    t = np.arange(0, (T - 1) * period_s + 1e-9, 1.0 / fps) / period_s
    i0 = np.minimum(t.astype(int), T - 1)
    i1 = np.minimum(i0 + 1, T - 1)
    w = (t - i0)[:, None].astype(a.dtype)
    return (1 - w) * a[i0] + w * a[i1]


RIG_UNITS = None          # real.driver.Units of the rig checkout (set by --rig-root): state and action are then written in the real robot's LeRobot degrees


class Game:
    """One trace + log; per-ply slices of the active arm's joint states / commanded targets and the qpos to render."""

    def __init__(self, ik_root: Path, prefix: Path):
        sys.path.insert(0, str(ik_root))
        self.z = np.load(str(prefix) + ".trace.npz", allow_pickle=False)
        self.log = json.load(open(str(prefix) + "_log.json"))
        self.meta = pickle.loads(self.z["meta"].tobytes())
        self.period = float(self.z["frame_period_s"])
        self.events = json.loads(str(self.z["events"]))
        self.prefix = prefix
        from rigsupport import register_for
        register_for(prefix)                                  # a game on the real rig names measured piece profiles that must be registered before the scene is rebuilt
        from ik_chess import scene
        self.model, self.mmeta = scene.build(self.meta["layout"], arm=self.meta["arm"], style=self.meta["style"])

    def plies(self):
        return self.log["plies"]

    def episode(self, ply: dict) -> dict:
        n = ply["ply"]
        idx = np.nonzero(self.z["ply"] == n)[0]
        ev = [e for e in self.events if e["frame"] in set(idx.tolist())]
        grasp = next((e for e in ev if e["type"] == "grasp"), None)
        arm = int((grasp or next((e for e in ev if e["type"] == "ply_start"), {"arm": 0}))["arm"])
        piece = (grasp or {}).get("piece") or ""
        rb = self.mmeta["robots"][arm]
        q = self.z["q"][idx]
        qs, qa = q[:, rb["qadr"]], self.z["ctrl"][idx][:, 6 * arm:6 * arm + 6]
        if RIG_UNITS is not None:
            conv = lambda M: np.array([[RIG_UNITS.to_lerobot(r)[f"{j}.pos"] for j in JOINTS] for r in M], np.float32)   # noqa: E731
            state, act = conv(qs), conv(qa)
        else:
            state, act = np.rad2deg(qs).astype(np.float32), np.rad2deg(qa).astype(np.float32)
        return dict(ply=n, arm=arm, piece=piece, q=q, state=state, action=act, events=ev,
                    task=instruction(ply, ev, piece.split("_")[1] if "_" in piece else ""))


def rss_mb(pid=None):
    """Resident set size of this process (or `pid`) in MB, from /proc."""
    with open(f"/proc/{pid or 'self'}/status") as f:
        for line in f:
            if line.startswith("VmRSS:"):
                return int(line.split()[1]) / 1024.0
    return -1.0


def render_episode(args):
    """Worker: render overhead + wrist frames for one episode's resampled qpos -> uint8 (T,360,640,3) x2."""
    import mujoco
    ik_root, prefix, ply_n, wrist_arm, size = args
    g = _worker_game(ik_root, prefix)
    ep = g.episode(next(p for p in g.plies() if p["ply"] == ply_n))
    Q = resample(ep["q"], g.period)
    d = mujoco.MjData(g.model)
    if not hasattr(g, "rend"):                    # ONE renderer per worker and game: a new mujoco.Renderer per episode was never freed (~0.1 GB each)
        g.model.vis.quality.offsamples = 0        # no MSAA for training frames (the stock dataset's renders have none either)
        g.rend = mujoco.Renderer(g.model, size[1], size[0])
    rend = g.rend
    rend.scene.flags[mujoco.mjtRndFlag.mjRND_FOG] = True
    import time
    t0 = time.time()
    out = {"overhead": [], "wrist": []}
    for q in Q:
        d.qpos[:] = q
        mujoco.mj_forward(g.model, d)
        for key, cam in (("overhead", "overhead"), ("wrist", g.mmeta["robots"][ep["arm"]]["cam"])):
            rend.update_scene(d, camera=cam)
            out[key].append(rend.render().copy())
    import gc
    import hashlib
    hh = [hashlib.sha256(np.concatenate([out['overhead'][i], out['wrist'][i]]).tobytes()).hexdigest()[:16] for i in (0, len(Q) - 1)]
    n_rend = sum(1 for o in gc.get_objects() if isinstance(o, mujoco.Renderer))
    import os
    return ply_n, {k: np.stack(v) for k, v in out.items()}, time.time() - t0, dict(pid=os.getpid(), rss=rss_mb(), renderers=n_rend, frame_sha=hh)


_G = {}


def _worker_game(ik_root, prefix):
    key = (str(ik_root), str(prefix))
    if key not in _G:
        for old in _G.values():
            if hasattr(old, "rend"):
                old.rend.close()
        _G.clear()                      # one game's MjModel per worker: caching every game of a multi-game export used ~1 GB each and hit the RAM limit
        _G[key] = Game(Path(ik_root), Path(prefix))
    return _G[key]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ik-root", required=True, type=Path)
    ap.add_argument("--prefix", required=True, type=Path, nargs="+", help="game prefixes, each without .trace.npz / _log.json (in order)")
    ap.add_argument("--out", required=True, type=Path, help="output dataset root; written as PARTS <out>_pNN of --part-size episodes each")
    ap.add_argument("--plies", type=int, nargs="*", help="only these ply numbers (default all)")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--part-size", type=int, default=25, help="episodes per dataset part: lerobot's RAM grows by about 0.08 GB per episode written to one dataset (65 episodes hit 9 GB), so parts are merged later with merge_datasets.py")
    ap.add_argument("--episodes", type=int, nargs=2, metavar=("A", "B"), help="export only the accepted episodes A..B-1 of the game list (a PART job); the filter, the numbering and the provenance are the same as in a whole-game job")
    ap.add_argument("--exact-out", action="store_true", help="write the dataset to --out itself (no _pNN suffix): one part per job")
    ap.add_argument("--inproc", action="store_true", help="render in a thread of the main process instead of a worker process: no second copy of the baseline (torch, scene model)")
    ap.add_argument("--rig-root", type=Path, help="the real-rig checkout (nov21-int): joints are exported in the real robot's LeRobot degrees with names *.pos, robot_type so101_follower")
    ap.add_argument("--keep-rejected", action="store_true", help="also write rejected plies (labelled accepted=false); default drops them")
    ap.add_argument("--stream", action="store_true", help="lerobot streaming encoding (needs a large --queue and RAM; the PNG writer threads were safer)")
    ap.add_argument("--writer-threads", type=int, default=4, help="PNG writer threads when not streaming")
    ap.add_argument("--queue", type=int, default=1500, help="streaming encoder queue (frames): lerobot DROPS frames when it is full; the export fails if any were dropped")
    ap.add_argument("--crf", type=float, default=None, help="AV1 CRF (lerobot default and the stock dataset: 30); higher = smaller files")
    ap.add_argument("--size", type=int, nargs=2, default=(640, 360))
    a = ap.parse_args()

    import concurrent.futures as cf
    import logging

    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    class _Drop(logging.Handler):
        n = 0

        def emit(self, rec):
            if "dropped" in rec.getMessage():
                _Drop.n += 1
    logging.getLogger("lerobot.datasets.video_utils").addHandler(_Drop())
    global RIG_UNITS
    if a.rig_root:
        import rigsupport
        RIG_UNITS = rigsupport.units_for(a.rig_root)
    jn = [f"{j}.pos" for j in JOINTS] if a.rig_root else JOINTS
    img = {"dtype": "video", "shape": [a.size[1], a.size[0], 3], "names": ["height", "width", "channels"]}
    feats = {"observation.state": {"dtype": "float32", "shape": [6], "names": jn},
             "action": {"dtype": "float32", "shape": [6], "names": jn},
             "observation.images.overhead": img, "observation.images.wrist": img}
    pin = Path(a.ik_root).parent / "PIN_COMMIT.txt"
    parts_done = []

    def new_part(k):
        root = a.out if a.exact_out else a.out.parent / f"{a.out.name}_p{k:02d}"
        if root.exists():
            raise SystemExit(f"{root} exists; refusing to overwrite")
        kw = {"rgb_encoder": __import__("lerobot.configs.video", fromlist=["x"]).RGBEncoderConfig(crf=a.crf)} if a.crf else {}
        return root, LeRobotDataset.create(repo_id=f"local/{root.name}", fps=FPS, features=feats, root=root, robot_type="so101_follower" if a.rig_root else "so_follower", use_videos=True,
                                           streaming_encoding=a.stream, encoder_queue_maxsize=a.queue, image_writer_threads=0 if a.stream else a.writer_threads, **kw)

    def close_part(root, ds, labels, games, rejected):
        ds.finalize()
        n_frames = sum(e["frames"] for e in labels.values())
        info = json.load(open(root / "meta" / "info.json"))
        if _Drop.n or info["total_frames"] != n_frames or info["total_episodes"] != len(labels):
            raise SystemExit(f"EXPORT CORRUPT in {root.name}: {_Drop.n} dropped-frame warnings, info says {info['total_episodes']} episodes / {info['total_frames']} frames, expected {len(labels)} / {n_frames}")
        summary = dict(episodes=len(labels), frames=n_frames, recovery=sum(1 for e in labels.values() if e["recovery"]))
        json.dump(dict(fps=FPS, ik_pin_commit=pin.read_text().strip() if pin.exists() else None, filter=FILTER_RULE, summary=summary, games=games, episodes=labels), open(root / "meta" / "ply_labels.json", "w"), indent=1)
        json.dump(dict(ik_pin_commit=pin.read_text().strip() if pin.exists() else None, jaw_mu=sorted({e["jaw_mu"] for e in labels.values()}), noslip_iterations=sorted({e["noslip_iterations"] for e in labels.values()}), wrist_mount=[dict(t) for t in {tuple(sorted(e["wrist_mount"].items())) for e in labels.values()}], hold_oracle=sorted({str(e["hold_oracle"]) for e in labels.values()}), filter=FILTER_RULE), open(root / "meta" / "provenance.json", "w"), indent=1)
        parts_done.append(root.name)
        print(f"PART {root.name} {json.dumps(summary)}", flush=True)

    def ordered(ex, jobs, window):
        """Like ex.map but with at most `window` episodes in flight (ex.map would queue every rendered episode in RAM)."""
        import collections
        q = collections.deque()
        for j in jobs:
            q.append(ex.submit(render_episode, j))
            if len(q) >= window:
                yield q.popleft().result()
        while q:
            yield q.popleft().result()

    part = 0
    acc_i = 0                                           # accepted episodes seen so far, over all games of this job
    root, ds = new_part(part)
    labels, games, rejected_all, rejected = {}, {}, [], []
    n_total = 0
    with (cf.ThreadPoolExecutor(max_workers=1) if a.inproc else cf.ProcessPoolExecutor(max_workers=a.workers)) as ex:
        for prefix in a.prefix:
            g = Game(a.ik_root, prefix)
            plies = [p for p in g.plies() if not a.plies or p["ply"] in a.plies]
            eps = {p["ply"]: g.episode(p) for p in plies}
            pf = Path(str(prefix) + "_perturb.json")
            pj = json.load(open(pf)) if pf.exists() else {}
            pert = pj.get("plies", {})
            wrist_mount = pj.get("wrist_mount") or dict(pose="kripner_fit", ik_wrist_hw="0")   # games before the field existed used the original mount
            import os as _os
            if _os.environ.get("IK_WRIST_HW", "0") != str(wrist_mount.get("ik_wrist_hw", "0")):
                raise SystemExit(f"{prefix.name} was played with IK_WRIST_HW={wrist_mount.get('ik_wrist_hw')} but this export has IK_WRIST_HW={_os.environ.get('IK_WRIST_HW', '0')}: the wrist frames would be rendered with the wrong camera mount")
            noslip = pj.get("noslip_iterations", 0)               # IK_NOSLIP: MuJoCo no-slip iterations (0 = off: soft-contact creep present)
            jaw_mu = pj.get("jaw_mu", 2.2)                       # sim jaw friction of the run (2.2 = the original foam jaws); training can include, exclude or weight by it
            game_pin = pj.get("pin_commit") or (pin.read_text().strip() if pin.exists() else None)
            tf = Path(str(prefix) + "_touch.json")
            touch_all = json.load(open(tf))["plies"] if tf.exists() else None
            if touch_all is None:
                print(f"WARNING {prefix.name}: no touch metrics ({tf.name}); non-target displacement NOT checked", flush=True)
            af = Path(str(prefix) + "_arbiter.json")
            audit = json.load(open(af)) if af.exists() else {}
            viol = audit.get("violations") if af.exists() else None
            if viol is None:
                print(f"WARNING {prefix.name}: no arbiter audit ({af.name}); arbiter violations NOT checked", flush=True)
            games[prefix.name] = dict(ik_pin_commit=game_pin, jaw_mu=jaw_mu, noslip_iterations=noslip, wrist_mount=wrist_mount, arbiter_commit=audit.get("arbiter_commit"), source=str(prefix), args=g.log.get("args"),
                                      hold_oracle=g.log.get("args", {}).get("hold_oracle"), plies=len(plies))
            verdict = {}
            for p in plies:
                n = p["ply"]
                vs = [v for v in (viol or []) if v.get("ply") == n]
                corr = bool(p["retries"] or any(x.get("adjusted") for x in p.get("adjusts", [])))
                tj = touch_all.get(str(n)) if touch_all is not None else None
                verdict[n] = accept(p, vs, str(n) in pert, corr, touch=tj)
                if verdict[n]:
                    rejected.append(dict(game=prefix.name, ply=n, san=p["san"], reasons=verdict[n]))
            plies = [p for p in plies if a.keep_rejected or not verdict[p["ply"]]]
            n_acc_game = len(plies)
            if a.episodes:
                plies = plies[max(0, a.episodes[0] - acc_i):max(0, a.episodes[1] - acc_i)]
            first_idx = max(0, (a.episodes[0] - acc_i) if a.episodes else 0)
            acc_i += n_acc_game
            jobs = [(str(a.ik_root), str(prefix), p["ply"], eps[p["ply"]]["arm"], tuple(a.size)) for p in plies]
            for k_in_game, (ply_n, im, t_render, wstat) in enumerate(ordered(ex, jobs, a.workers)):
                ep, pl = eps[ply_n], next(p for p in plies if p["ply"] == ply_n)
                S, A = resample(ep["state"], g.period), resample(ep["action"], g.period)
                t1 = time.time()
                for t in range(len(S)):
                    ds.add_frame({"observation.state": S[t], "action": A[t], "observation.images.overhead": im["overhead"][t],
                                  "observation.images.wrist": im["wrist"][t], "task": ep["task"]})
                t2 = time.time()
                ds.save_episode()
                T_ACC.append((len(S), t_render, t2 - t1, time.time() - t2))
                labels[len(labels)] = dict(game_episode_index=first_idx + k_in_game, frame_sha256=wstat["frame_sha"], game=prefix.name, ik_pin_commit=game_pin, jaw_mu=jaw_mu, noslip_iterations=noslip, wrist_mount=wrist_mount, arbiter_commit=games[prefix.name]["arbiter_commit"],
                                           hold_oracle=games[prefix.name]["hold_oracle"], boardscan=bool((g.log.get("args") or {}).get("boardscan")),
                                           ply=ply_n, san=pl["san"], kind=pl["kind"], task=ep["task"], arm=ep["arm"], piece=ep["piece"],
                                           success=bool(pl["ok"]), first_try=bool(pl["first_try_ok"]), retries=pl["retries"],
                                           err_mm=pl["err_mm"], knocked=pl["knocked"], state_restores=pl.get("state_restores"),
                                           eventual_ok_no_restore=pl.get("eventual_ok_no_restore"), events=ep["events"], frames=len(S),
                                           accepted=not verdict[ply_n], reject_reasons=verdict[ply_n],
                                           warnings=(["drag_%.1fmm" % drag_mm(touch_all.get(str(ply_n)))] if touch_all and DRAG_WARN_MM < drag_mm(touch_all.get(str(ply_n))) <= DRAG_REJECT_MM else []),
                                           perturbation=pert.get(str(ply_n)), recovery=str(ply_n) in pert,
                                           corrected=bool(pl["retries"] or any(x.get("adjusted") for x in pl.get("adjusts", []))))
                n_total += 1
                print(f"{prefix.name} ply {ply_n} {pl['san']}: {len(S)} frames, ok={pl['ok']}", flush=True)
                print(f"MEM episode {n_total} main_rss_mb {rss_mb():.0f} worker_pid {wstat['pid']} worker_rss_mb {wstat['rss']:.0f} live_renderers {wstat['renderers']}", flush=True)
                if not a.exact_out and len(labels) >= a.part_size:
                    close_part(root, ds, labels, games, rejected)
                    part += 1
                    root, ds = new_part(part)
                    labels, games = {}, {k: v for k, v in games.items() if k == prefix.name}
    if labels:
        close_part(root, ds, labels, games, rejected)
    else:
        import shutil
        shutil.rmtree(root, ignore_errors=True)
    json.dump(dict(parts=parts_done, rejected=rejected, episodes=n_total), open(a.out.parent / f"{a.out.name}_rejected.json", "w"), indent=1)
    n_all = n_total + (0 if a.keep_rejected else len(rejected))
    print("SUMMARY", json.dumps(dict(plies_total=n_all, exported=n_total, rejected=len(rejected), rejection_rate=round(len(rejected) / max(1, n_all), 3), parts=parts_done)), flush=True)
    if T_ACC:
        fr = sum(t[0] for t in T_ACC)
        print(f"TIMING frames {fr}: render {sum(t[1] for t in T_ACC):.0f} s (worker cpu, {fr / max(1e-9, sum(t[1] for t in T_ACC)):.1f} f/s per worker), add_frame {sum(t[2] for t in T_ACC):.0f} s, save_episode/encode {sum(t[3] for t in T_ACC):.0f} s ({fr / max(1e-9, sum(t[3] for t in T_ACC)):.1f} f/s)", flush=True)


if __name__ == "__main__":
    main()
