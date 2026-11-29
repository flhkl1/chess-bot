"""Score the wrist close look on captured known positions (issue #21, cb-9r03): the FIRST real numbers for "reader + close looks".

Input: finished boards from `known_capture run` (board_*.json, label_source human, views = overhead, diagonal and the wrist coverage set with pose and joint state).
For every board and every view the trained reader (train13_B_full, calibrated; the same one as the benchmark) gives a (64,13) posterior; wrist views are read with the board corners
PROJECTED into the undistorted wrist frame from the calibrated pose (a close view never shows four corners) and only squares that sit inside the frame with margin and at >= px_min
pixels count (weight 1, else 0). Fusion is percep-model's `read_view.fuse` (prior divided out per view, tempered).

Per board it reports, against the labels the operator set up:
  fixed          overhead + diagonal fused (what the runner has today)
  <rule>         fixed + only the wrist looks a trigger rule would take: flag squares by the fixed posterior (p_max < 0.9, < 0.99, or the k least certain), greedy-cover the flags with
                 captured wrist views (each look = one captured view), fuse those views -> pieces right, boards right, flags per board, looks per board
  all_wrist      fixed + every captured wrist view (the upper bound of the close look, at the full time cost)
  wrist_only     each wrist view alone on its well-seen squares, by elevation bin (how good is one close look)
Parameters are fixed here BEFORE the first real run: tau_fixed 1.0, tau_wrist 0.6 (and 1.0 reported next to it), px_min 70, pad 0.25 square, max 12 looks.

  python -m ik_chess.perception.score_wristlook --captures DIR --out OUT [--ckpt squares13.pt --calib calib_T_bias.json]   (GPU: run through dibs)
A reader object with `.read(img_bgr, camera, K, dist, R, t) -> (64,13)` can be passed to `score_boards` (the tests pass a stub)."""
from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[3]
FIXED = ("overhead", "diagonal")
TAU_FIXED, TAU_WRIST, PX_MIN, PAD, MAX_LOOKS = 1.0, 0.6, 70.0, 0.25, 12
RULES = (("p<0.9", ("thr", 0.9)), ("p<0.99", ("thr", 0.99)), ("least certain 4", ("topk", 4)), ("least certain 8", ("topk", 8)))
EL_BINS = (("<45", 0, 45), ("45-60", 45, 60), (">=60", 60, 91))


def _fuse(*a, **k):
    from .reader_bridge import reader_module
    return reader_module().fuse(*a, **k)


def _prior():
    from .reader_bridge import reader_module
    return np.asarray(reader_module().PRIOR, float)


# ------------------------------------------------------------------------------------------------ geometry from the captured pose
def project(R, t, K, pts_su):
    """Board points (square units, z up) -> pixels of the UNDISTORTED image with pinhole K; third output = depth (>0 in front of the camera)."""
    X = (np.asarray(R, float) @ np.asarray(pts_su, float).T).T + np.asarray(t, float)
    uv = (np.asarray(K, float) @ X.T).T
    return uv[:, :2] / np.maximum(uv[:, 2:3], 1e-9), X[:, 2]


def corners_px(R, t, K):
    """a1, h1, h8, a8 playing-area corners in the undistorted frame (may lie outside the frame: a close view)."""
    return project(R, t, K, [[0, 0, 0], [8, 0, 0], [8, 8, 0], [0, 8, 0]])[0]


def square_geometry(R, t, K, size, pad=PAD):
    """(vis[64] bool, px[64]): a square is usable when its cell grown by `pad` square on every side lies fully inside the frame and in front of the camera; px = mean side length in pixels."""
    W, H = size
    vis, px = np.zeros(64, bool), np.zeros(64)
    for s in range(64):
        f, r = s % 8, s // 8
        quad = [[f - pad, r - pad, 0], [f + 1 + pad, r - pad, 0], [f + 1 + pad, r + 1 + pad, 0], [f - pad, r + 1 + pad, 0]]
        uv, z = project(R, t, K, quad)
        inner, _ = project(R, t, K, [[f, r, 0], [f + 1, r, 0], [f + 1, r + 1, 0], [f, r + 1, 0]])
        px[s] = float(np.mean([np.linalg.norm(inner[(i + 1) % 4] - inner[i]) for i in range(4)]))
        vis[s] = bool((z > 0).all() and (uv[:, 0] >= 0).all() and (uv[:, 0] <= W).all() and (uv[:, 1] >= 0).all() and (uv[:, 1] <= H).all())
    return vis, px


# ------------------------------------------------------------------------------------------------ trigger rules and look selection
def flag_squares(p_fixed, rule):
    kind, v = rule
    pmax = np.asarray(p_fixed).max(1)
    if kind == "thr":
        return np.flatnonzero(pmax < v)
    return np.argsort(pmax)[: int(v)]


def select_looks(flagged, usable, max_looks=MAX_LOOKS):
    """Greedy set cover: usable[v, 64] bool (wrist view v sees square s well). Returns (chosen view indices, flagged squares left uncovered)."""
    left = set(int(s) for s in flagged)
    chosen = []
    while left and len(chosen) < max_looks:
        gain = [len(left & set(np.flatnonzero(u).tolist())) for u in usable]
        j = int(np.argmax(gain)) if len(gain) else -1
        if j < 0 or gain[j] == 0:
            break
        chosen.append(j)
        left -= set(np.flatnonzero(usable[j]).tolist())
    return chosen, sorted(left)


def _stats(pred, y):
    occ = y > 0
    return dict(sq=int((pred == y).sum()), n=64, piece_ok=int(((pred == y) & occ).sum()), occ=int(occ.sum()), exact=bool((pred == y).all()))


# ------------------------------------------------------------------------------------------------ scoring
def read_board(board, root, reader, intr):
    """-> list of dict(view, camera, probs (64,13), vis (64), px (64), el)."""
    import cv2
    out = []
    for i, v in enumerate(board["views"]):
        K, dist, size = intr[v["camera"]]
        R, t = np.array(v["pose"]["R"], float), np.array(v["pose"]["t"], float)
        im = cv2.imread(str(Path(root) / v["image"]))
        if im is None:
            raise FileNotFoundError(Path(root) / v["image"])
        probs = np.asarray(reader.read(im, v["camera"], K, dist, R, t), float)
        vis, px = square_geometry(R, t, K, size)
        out.append(dict(view=i, camera=v["camera"], probs=probs, vis=vis, px=px, el=float(v.get("wrist", {}).get("elevation_deg", np.nan))))
    return out


def score_board(board, reads, tau_wrist=TAU_WRIST, px_min=PX_MIN):
    y = np.array(board["labels"])
    prior = _prior()
    fx = [r for r in reads if r["camera"] in FIXED]
    wr = [r for r in reads if r["camera"] == "wrist"]
    if not fx or not wr:
        raise ValueError(f"{board['board_id']}: needs fixed and wrist views")
    w_fixed = [np.ones(64) for _ in fx]
    p_fixed = _fuse(np.stack([r["probs"] for r in fx]), prior, tau=TAU_FIXED, weights=np.stack(w_fixed))
    usable = np.stack([r["vis"] & (r["px"] >= px_min) for r in wr])
    res = dict(board_id=board["board_id"], position=board.get("position"), n_pieces=int((y > 0).sum()), n_wrist_views=len(wr),
               overhead_only=_stats(fx[0]["probs"].argmax(1), y), fixed=_stats(p_fixed.argmax(1), y))

    def with_looks(idx, tau):
        if not idx:
            return p_fixed
        P = np.stack([r["probs"] for r in fx] + [wr[j]["probs"] for j in idx])
        W = np.stack(w_fixed + [usable[j].astype(float) for j in idx])
        tau_v = np.array([TAU_FIXED] * len(fx) + [tau] * len(idx))
        return _fuse(P, prior, tau=tau_v, weights=W)

    for name, rule in RULES:
        flags = flag_squares(p_fixed, rule)
        idx, left = select_looks(flags, usable)
        for tag, tau in (("", tau_wrist), ("@tau1", 1.0)):
            pf = with_looks(idx, tau)
            res[name + tag] = dict(**_stats(pf.argmax(1), y), flags=int(len(flags)), looks=len(idx), uncovered_flags=len(left),
                                   flag_errors=int(((p_fixed.argmax(1) != y)[flags]).sum()) if len(flags) else 0,
                                   fixed_errors_total=int((p_fixed.argmax(1) != y).sum()))
    for tag, tau in (("", tau_wrist), ("@tau1", 1.0)):
        res["all_wrist" + tag] = dict(**_stats(with_looks(list(range(len(wr))), tau).argmax(1), y), looks=len(wr))
    wo = []
    for r in wr:
        m = r["vis"] & (r["px"] >= px_min)
        if m.any():
            pred = r["probs"].argmax(1)
            wo.append(dict(el=r["el"], n=int(m.sum()), right=int((pred[m] == y[m]).sum()), fixed_right=int((p_fixed.argmax(1)[m] == y[m]).sum())))
    res["wrist_only_views"] = wo
    return res


def aggregate(results):
    """Totals over boards: squares %, pieces right %, boards right %, flags and looks per board, per rule."""
    out = {}
    keys = ["overhead_only", "fixed"] + [n for n, _ in RULES] + [n + "@tau1" for n, _ in RULES] + ["all_wrist", "all_wrist@tau1"]
    nb = len(results)
    for k in keys:
        rows = [r[k] for r in results if k in r]
        if not rows:
            continue
        d = dict(boards=len(rows), squares_pct=100 * sum(r["sq"] for r in rows) / (64 * len(rows)), pieces_pct=100 * sum(r["piece_ok"] for r in rows) / max(sum(r["occ"] for r in rows), 1),
                 exact_pct=100 * sum(r["exact"] for r in rows) / len(rows))
        if "looks" in rows[0]:
            d["looks_per_board"] = sum(r["looks"] for r in rows) / len(rows)
        if "flags" in rows[0]:
            d["flags_per_board"] = sum(r["flags"] for r in rows) / len(rows)
            d["flag_recall_pct"] = 100 * sum(r["flag_errors"] for r in rows) / max(sum(r["fixed_errors_total"] for r in rows), 1)
            d["uncovered_flags_per_board"] = sum(r["uncovered_flags"] for r in rows) / len(rows)
        out[k] = d
    bins = {}
    for r in results:
        for w in r["wrist_only_views"]:
            b = next((n for n, lo, hi in EL_BINS if lo <= (w["el"] if w["el"] == w["el"] else 0) < hi), "?")
            c = bins.setdefault(b, dict(squares=0, right=0, fixed_right=0))
            c["squares"] += w["n"]; c["right"] += w["right"]; c["fixed_right"] += w["fixed_right"]
    out["wrist_only_by_elevation"] = {b: dict(squares=c["squares"], wrist_right_pct=100 * c["right"] / max(c["squares"], 1), fixed_right_pct_same_squares=100 * c["fixed_right"] / max(c["squares"], 1)) for b, c in bins.items()}
    out["n_boards"] = nb
    return out


def score_boards(boards, root, reader, intr):
    return [score_board(b, read_board(b, root, reader, intr)) for b in boards]


def markdown(results):
    lines = ["# Wrist look on known positions: reader + close looks\n", f"{len(results)} boards. tau_fixed {TAU_FIXED}, tau_wrist {TAU_WRIST} (rows `@tau1` use 1.0), px_min {PX_MIN}, max {MAX_LOOKS} looks. Labels = the operator's FEN setup.\n"]
    groups = [("all positions", results)] + [(p, [r for r in results if r["position"] == p]) for p in sorted({r["position"] for r in results if r["position"]})]
    for name, rs in groups:
        a = aggregate(rs)
        lines.append(f"\n## {name} ({a['n_boards']} boards)\n\n| reading | squares % | pieces right % | boards right % | flags/board | looks/board | flagged share of the fixed errors |\n|---|---|---|---|---|---|---|")
        for k, d in a.items():
            if not isinstance(d, dict) or "pieces_pct" not in d:
                continue
            lines.append(f"| {k} | {d['squares_pct']:.1f} | {d['pieces_pct']:.1f} | {d['exact_pct']:.1f} | {d.get('flags_per_board', float('nan')):.2f} | {d.get('looks_per_board', 0):.2f} | {d.get('flag_recall_pct', float('nan')):.0f}% |")
        lines.append("\none wrist look alone, by camera elevation (squares seen at >= px_min): " + "; ".join(f"{b}: {d['wrist_right_pct']:.1f}% right vs {d['fixed_right_pct_same_squares']:.1f}% for the fixed reading on the same {d['squares']} squares" for b, d in a["wrist_only_by_elevation"].items()))
    return "\n".join(lines) + "\n"


# ------------------------------------------------------------------------------------------------ the real reader (GPU)
class Reader13:
    """train13_B_full + the global calibration (softmax(logits / T + bias)); reads one undistorted view with the board corners projected from the captured pose."""

    def __init__(self, ckpt, calib, arch="dinov2_b", device="cuda", raw_K=None):
        import torch
        self.raw_K = raw_K or {}
        p = ROOT / "src" / "pieces"
        sys.path[:0] = [str(p / "reader2"), str(p / "backbones"), str(p / "real" / "stress"), str(p), str(ROOT)]
        import baseline_dump as bd
        from train13 import Net13
        self.bd, self.torch = bd, torch
        self.net = Net13(arch, pretrained=False).to(device).eval()
        self.net.load_state_dict({k: v.float() if v.is_floating_point() else v for k, v in torch.load(ckpt, map_location="cpu").items()})
        c = json.loads(Path(calib).read_text())
        c = c.get("T_plus_class_bias", c)
        self.T, self.b = float(c["T"]), np.asarray(c.get("bias", c.get("b")), float)

    def read(self, im, camera, K, dist, R, t):
        import cv2
        K = np.asarray(K, float)
        und = cv2.undistort(im, np.asarray(self.raw_K.get(camera, K), float), np.asarray(dist, float), None, K) if dist is not None else im
        c = corners_px(R, t, K)
        out, _ = self.bd.read(self.net, und, c, K)
        z = out["logits"] / self.T + self.b
        e = np.exp(z - z.max(1, keepdims=True))
        return e / e.sum(1, keepdims=True)


def intrinsics_for(rig):
    """({camera: (K_projection, dist, (W, H))}, {camera: K_raw}). The fixed cameras undistort with their own K; the wrist frame is undistorted into the rig's `wrist_K` (the new camera matrix the
    capture poses and the hand-eye were computed with), from the raw K and distortion of camera_intrinsics_wrist.json."""
    out, raw = {}, {}
    for cam in FIXED:
        c = rig.cams[cam].cam
        out[cam] = (np.asarray(c.K, float), np.asarray(c.dist, float), tuple(rig.cams[cam].size))
        raw[cam] = np.asarray(c.K, float)
    d = json.loads((Path(rig.cfg.intrinsics_dir) / "camera_intrinsics_wrist.json").read_text())
    out["wrist"] = (np.asarray(rig.wrist_K, float), np.asarray(d["dist"], float), tuple(rig.wrist_size))
    raw["wrist"] = np.asarray(d["K"], float)
    return out, raw


def load_boards(root):
    from .capture import capture_format
    cf = capture_format()
    boards = []
    for p in sorted(Path(root).rglob("board_*.json")):
        d = cf.validate(json.loads(p.read_text()))
        if d["label_source"] != "human":
            continue
        d["_path"] = str(p)
        boards.append(d)
    return boards


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--captures", required=True, help="the --out dir of known_capture run (its sessions/ is searched)")
    ap.add_argument("--out", required=True)
    ap.add_argument("--ckpt", default=os.path.expanduser("~/.cache/claude-scratch/percep-model/train13_B_full/squares13.pt"))
    ap.add_argument("--calib", default=str(ROOT / "ik_chess" / "docs" / "wrist_look" / "reader_calib_B_full.json"))
    ap.add_argument("--config", default=None)
    ap.add_argument("--device", default="cuda")
    a = ap.parse_args(argv)
    from .rig import Rig
    rig = Rig.load(a.config)
    boards = load_boards(a.captures)
    if not boards:
        raise SystemExit(f"no finished human-labelled boards under {a.captures}")
    sess_root = {b["board_id"]: Path(b["_path"]).parents[1] for b in boards}
    intr, raw_K = intrinsics_for(rig)
    reader = Reader13(a.ckpt, a.calib, device=a.device, raw_K=raw_K)
    results = []
    for b in boards:
        results.append(score_board(b, read_board(b, sess_root[b["board_id"]], reader, intr)))
        print("scored", b["board_id"], b.get("position"), flush=True)
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "wristlook_scores.json").write_text(json.dumps(dict(boards=results, aggregate=aggregate(results)), indent=1, default=float))
    (out / "wristlook_scores.md").write_text(markdown(results))
    print(markdown(results))


if __name__ == "__main__":
    main()
