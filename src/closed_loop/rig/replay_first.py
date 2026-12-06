"""Offline: the first looks of recorded runs again, with the recorded FK prediction and with a seeded one. No arm, no camera.
   cl-env python replay_first.py [--seed] RUN_DIR..."""
import sys, os, json, argparse, time
import numpy as np, cv2
SRC = os.path.expanduser(os.environ.get("CL_SRC", "~/Desktop/chess/yuan-closed-loop/src")) + "/closed_loop"
sys.path.insert(0, SRC)
import run_real
import controller

def rotvec_deg(R):
    v, _ = cv2.Rodrigues(R)
    return np.degrees(v.ravel())

ap = argparse.ArgumentParser(); ap.add_argument("runs", nargs="+"); ap.add_argument("--rot", action="store_true"); ap.add_argument("--no-frames", action="store_true")
ap.add_argument("--device", default="cpu")
a = ap.parse_args()
np.set_printoptions(precision=1, suppress=True)
per = None
tot = {"fk": [0, 0], "seed": [0, 0]}
for run in a.runs:
    meta = json.load(open(run + "/run_meta.json"))
    T_RB = np.array(meta["T_RB"]); base = np.linalg.inv(T_RB)[:3, 3]
    L = [json.loads(l) for l in open(run + "/looks.jsonl")]
    truth = next((np.array(r["T_cam_meas"]) for r in L if r.get("T_cam_meas") and str(r.get("tag", "")).startswith("hover") and not str(r["tag"]).startswith("hoverin")), None)
    for r in L:
        tag = str(r.get("tag", ""))
        if not tag.startswith("hover") or tag.startswith("hoverin") or r.get("trusted") or "T_cam_pred" not in r:
            continue
        pred = np.array(r["T_cam_pred"])
        reach = np.linalg.norm(pred[:2, 3] - base[:2])
        if a.rot and r.get("T_cam_meas"):
            Tm = np.array(r["T_cam_meas"]); rad = (pred[:2, 3] - base[:2]) / reach
            tang = np.array([-rad[1], rad[0], 0.0])
            rv = rotvec_deg(Tm[:3, :3] @ pred[:3, :3].T)
            print(f"{os.path.basename(run)} {tag}: cam reach {reach*1000:.0f} mm, offset {(Tm[:3,3]-pred[:3,3])*1000}, rotation meas<-pred (deg, board frame) {rv}, "
                  f"about the tangential axis {rv @ tang:+.2f}, radial {rv[:2] @ rad:+.2f}, vertical {rv[2]:+.2f}")
        if a.no_frames:
            continue
        if per is None:
            ns = argparse.Namespace(**meta["args"]); ns.device = a.device
            per = run_real.perception(ns, np.array(meta["K"]), 0.0)
        seeded = controller.droop_prior(pred, base, *controller.SEED_DEFAULT) if hasattr(controller, "droop_prior") else None
        for f in (r.get("frames_all") or [r.get("frame")]):
            img = cv2.imread(os.path.join(run, f)) if f else None
            if img is None:
                continue
            out = []
            for name, P in (("fk", pred), ("seed", seeded)):
                if P is None:
                    continue
                t0 = time.time(); bp = per.board_pose(img, P, trusted=False); dt = time.time() - t0
                tot[name][1] += 1; tot[name][0] += bool(bp["ok"])
                if bp["ok"]:
                    e = "" if truth is None else f" {np.linalg.norm(bp['T'][:3,3]-truth[:3,3])*1000:.1f} mm from the run's own pose"
                    out.append(f"{name}: OK {bp.get('mode','lattice')} n={bp.get('n')} |pose-pred| {np.linalg.norm(bp['T'][:3,3]-P[:3,3])*1000:.1f} mm{e} ({dt*1000:.0f} ms)")
                else:
                    out.append(f"{name}: -- {str(bp.get('why'))[:70]}")
            print(f"{os.path.basename(run)} {f}: " + " || ".join(out))
print("first-look frames with a pose:", {k: f"{v[0]}/{v[1]}" for k, v in tot.items()})
