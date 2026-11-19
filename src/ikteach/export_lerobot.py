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
import pickle
import sys
from pathlib import Path

import numpy as np

FPS = 30
JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
PIECE = {"K": "king", "Q": "queen", "R": "rook", "B": "bishop", "N": "knight", "P": "pawn"}


def instruction(ply: dict, events: list[dict], piece_letter: str) -> str:
    """'Move the knight from g1 to f3' (+ capture / castling / promotion variants), from the ply's log entry."""
    ps = next((e for e in events if e["type"] == "ply_start"), None)
    uci = (ps or {}).get("text", "")
    src, dst = uci[:2], uci[2:4]
    name = PIECE.get(piece_letter, "piece")
    kind, san = ply.get("kind", "normal"), ply.get("san", "")
    if kind == "castle":
        return "Castle " + ("queenside" if san.count("-") == 2 else "kingside")
    s = f"Move the {name} from {src} to {dst}"
    if kind == "capture":
        s = f"Capture on {dst} with the {name} from {src}"
    if "=" in san:
        s += f" and promote to a {PIECE.get(san.split('=')[1][0], 'queen')}"
    return s


def resample(a: np.ndarray, period_s: float, fps: int = FPS) -> np.ndarray:
    """Linear resample of a (T, D) trace sampled every `period_s` seconds to `fps` (the renderer does the same to qpos)."""
    T = len(a)
    t = np.arange(0, (T - 1) * period_s + 1e-9, 1.0 / fps) / period_s
    i0 = np.minimum(t.astype(int), T - 1)
    i1 = np.minimum(i0 + 1, T - 1)
    w = (t - i0)[:, None].astype(a.dtype)
    return (1 - w) * a[i0] + w * a[i1]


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
        state = np.rad2deg(q[:, rb["qadr"]]).astype(np.float32)
        act = np.rad2deg(self.z["ctrl"][idx][:, 6 * arm:6 * arm + 6]).astype(np.float32)
        return dict(ply=n, arm=arm, piece=piece, q=q, state=state, action=act, events=ev,
                    task=instruction(ply, ev, piece.split("_")[1] if "_" in piece else ""))


def render_episode(args):
    """Worker: render overhead + wrist frames for one episode's resampled qpos -> uint8 (T,360,640,3) x2."""
    import mujoco
    ik_root, prefix, ply_n, wrist_arm, size = args
    g = _worker_game(ik_root, prefix)
    ep = g.episode(next(p for p in g.plies() if p["ply"] == ply_n))
    Q = resample(ep["q"], g.period)
    d = mujoco.MjData(g.model)
    rend = mujoco.Renderer(g.model, size[1], size[0])
    rend.scene.flags[mujoco.mjtRndFlag.mjRND_FOG] = True
    out = {"overhead": [], "wrist": []}
    for q in Q:
        d.qpos[:] = q
        mujoco.mj_forward(g.model, d)
        for key, cam in (("overhead", "overhead"), ("wrist", g.mmeta["robots"][ep["arm"]]["cam"])):
            rend.update_scene(d, camera=cam)
            out[key].append(rend.render().copy())
    return ply_n, {k: np.stack(v) for k, v in out.items()}


_G = {}


def _worker_game(ik_root, prefix):
    key = (str(ik_root), str(prefix))
    if key not in _G:
        _G[key] = Game(Path(ik_root), Path(prefix))
    return _G[key]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--ik-root", required=True, type=Path)
    ap.add_argument("--prefix", required=True, type=Path, help="path without .trace.npz / _log.json")
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--plies", type=int, nargs="*", help="only these ply numbers (default all)")
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--size", type=int, nargs=2, default=(640, 360))
    a = ap.parse_args()

    import concurrent.futures as cf

    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    g = Game(a.ik_root, a.prefix)
    plies = [p for p in g.plies() if not a.plies or p["ply"] in a.plies]
    eps = {p["ply"]: g.episode(p) for p in plies}
    img = {"dtype": "video", "shape": [a.size[1], a.size[0], 3], "names": ["height", "width", "channels"]}
    feats = {"observation.state": {"dtype": "float32", "shape": [6], "names": JOINTS},
             "action": {"dtype": "float32", "shape": [6], "names": JOINTS},
             "observation.images.overhead": img, "observation.images.wrist": img}
    if a.out.exists():
        raise SystemExit(f"{a.out} exists; refusing to overwrite")
    ds = LeRobotDataset.create(repo_id=f"local/{a.out.name}", fps=FPS, features=feats, root=a.out, robot_type="so_follower",
                               use_videos=True, streaming_encoding=False)
    labels = {}
    jobs = [(str(a.ik_root), str(a.prefix), p["ply"], eps[p["ply"]]["arm"], tuple(a.size)) for p in plies]
    with cf.ProcessPoolExecutor(max_workers=a.workers) as ex:
        for ply_n, im in ex.map(render_episode, jobs):          # ordered, so episode_index follows the game
            ep, pl = eps[ply_n], next(p for p in plies if p["ply"] == ply_n)
            S, A = resample(ep["state"], g.period), resample(ep["action"], g.period)
            for t in range(len(S)):
                ds.add_frame({"observation.state": S[t], "action": A[t], "observation.images.overhead": im["overhead"][t],
                              "observation.images.wrist": im["wrist"][t], "task": ep["task"]})
            ds.save_episode()
            labels[len(labels)] = dict(ply=ply_n, san=pl["san"], kind=pl["kind"], task=ep["task"], arm=ep["arm"], piece=ep["piece"],
                                       success=bool(pl["ok"]), first_try=bool(pl["first_try_ok"]), retries=pl["retries"],
                                       err_mm=pl["err_mm"], knocked=pl["knocked"], state_restores=pl.get("state_restores"),
                                       eventual_ok_no_restore=pl.get("eventual_ok_no_restore"), events=ep["events"], frames=len(S))
            print(f"ply {ply_n} {pl['san']}: {len(S)} frames, ok={pl['ok']}", flush=True)
    ds.finalize()
    json.dump(dict(source=str(a.prefix), fps=FPS, episodes=labels), open(a.out / "meta" / "ply_labels.json", "w"), indent=1)


if __name__ == "__main__":
    main()
