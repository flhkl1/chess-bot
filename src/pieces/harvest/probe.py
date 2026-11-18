"""Probe candidate videos: 5 frames each (15..75 % of the duration) -> read_frames (board candidates + elevation) -> per-video score + contact sheet.
  python probe.py fetch cands.jsonl-like list file (lines 'video dur')   -> data/harvest/probe/all/<video>_<t>.jpg
  python probe.py score                                                  -> data/harvest/disc/probe.jsonl  (per video: n_board, median elev, overlay frames)
Run read_frames.py over data/harvest/probe/all through dibs between the two steps."""
import json, os, sys, time, glob
import numpy as np
sys.path[:0] = ["src/pieces/harvest", "src/pieces/real/stress", "src/pieces"]
FR = [0.15, 0.35, 0.55, 0.75]
P = "data/harvest/probe"


def fetch(lst):
    """two dense windows per video (35 % and 65 % of the duration, 10 min each, 1 frame / 30 s): the board shots show up, studio shots do not"""
    import fetch as F
    os.makedirs(f"{P}/all", exist_ok=True)
    for l in open(lst):
        v, dur = l.split()[:2]
        dur = float(dur)
        if glob.glob(f"{P}/all/{v}_*.jpg"):
            continue
        try:
            for f0 in (0.5,):
                F.scan(v, int(dur * f0), 900, 30, f"{P}/tmp_{v}", h=720)
        except Exception as e:
            print(v, "fail", str(e)[:80], flush=True); time.sleep(10); continue
        for f in glob.glob(f"{P}/tmp_{v}/*.jpg"):
            os.replace(f, f"{P}/all/{v}_{os.path.basename(f)}")
        os.rmdir(f"{P}/tmp_{v}"); print(v, "ok", flush=True); time.sleep(2)


def axis_aligned(q, tol=4.0):
    """digital screen boards: every edge within `tol` deg of the image axes"""
    q = np.asarray(q, float)
    for i in range(4):
        d = q[(i + 1) % 4] - q[i]
        a = abs(np.degrees(np.arctan2(d[1], d[0]))) % 90
        if min(a, 90 - a) > tol:
            return False
    return True


def score():
    from pose import focal_elev
    res = {}
    for l in open(f"{P}/reads.jsonl"):
        r = json.loads(l); v = r["id"].rsplit("_", 1)[0]
        H, W = r["shape"]
        s = res.setdefault(v, {"video": v, "frames": 0, "board": 0, "overlay": 0, "elev": [], "inl": [], "side": [], "good": 0, "hi": 0})
        s["frames"] += 1
        cs = [c for c in r["cands"] if not c["overlay"] and c["inliers"] >= 25 and not axis_aligned(c["quad"])]
        s["overlay"] += any(c["overlay"] for c in r["cands"])
        if cs:
            c = max(cs, key=lambda c: c["inliers"]); s["board"] += 1
            q = np.array(c["quad"]); s["elev"].append(float(focal_elev(q, W, H)[1])); s["inl"].append(c["inliers"]); sd = float(np.sqrt(abs(0.5 * abs((q[1] - q[0])[0] * (q[3] - q[0])[1] - (q[1] - q[0])[1] * (q[3] - q[0])[0] + (q[3] - q[2])[0] * (q[1] - q[2])[1] - (q[3] - q[2])[1] * (q[1] - q[2])[0])))); s["side"].append(sd); s["good"] += sd >= 200; s["hi"] += (sd >= 200 and s["elev"][-1] >= 30)
    with open("data/harvest/disc/probe.jsonl", "w") as fo:
        for s in res.values():
            s["elev"] = round(float(np.median(s["elev"])), 1) if s["elev"] else None; s["inl"] = int(np.median(s["inl"])) if s["inl"] else 0; s["side"] = int(np.median(s["side"])) if s["side"] else 0
            fo.write(json.dumps(s) + "\n")
    print(len(res), "videos;", sum(s["board"] >= 3 for s in res.values()), "with a board in >=3/5 frames")


if __name__ == "__main__":
    fetch(sys.argv[2]) if sys.argv[1] == "fetch" else score()
