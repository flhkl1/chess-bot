"""Where do the 13-class reader's per-square errors sit? From val_logits.npz (train13) + manifest corners: near vs far half of the
picture, per true class, side flips vs type errors vs occupancy errors; per-square error rate and how few squares carry the error."""
import json, os, sys
import cv2, numpy as np
d = np.load(sys.argv[1], allow_pickle=True); L, Y = d["logits"], d["y"]
rows = []
for ln in open("dataset/manifests/combined_val.jsonl"):
    r = json.loads(ln)
    if r.get("corners") and r.get("labels") and os.path.exists("dataset/" + r["path"]):
        rows.append(r)
assert len(rows) == len(Y), (len(rows), len(Y))
P = L.argmax(-1)
far = np.zeros_like(Y, bool)
for i, r in enumerate(rows):
    H = cv2.getPerspectiveTransform(np.float32([[0, 0], [8, 0], [8, 8], [0, 8]]), np.float32(r["corners"]))
    p = cv2.perspectiveTransform(np.float32([[[(k % 8) + .5, (k // 8) + .5] for k in range(64)]]), H)[0]
    far[i] = p[:, 1] < np.median(p[:, 1])
N = ["empty", "P", "N", "B", "R", "Q", "K", "p", "n", "b", "r", "q", "k"]
wrong = P != Y
tY, tP = np.where(Y <= 6, Y, Y - 6), np.where(P <= 6, P, P - 6)
occ_y, occ_p = Y > 0, P > 0
kinds = {"empty_to_piece": wrong & ~occ_y, "piece_to_empty": wrong & occ_y & ~occ_p, "side_flip": wrong & occ_y & occ_p & (tY == tP), "type_error": wrong & occ_y & occ_p & (tY != tP)}
tot = wrong.sum()
out = {"squares": int(Y.size), "sq_err": float(wrong.mean()), "boards": int(len(Y)), "boards_exact": float((~wrong.any(1)).mean()),
       "near_err": float(wrong[~far].mean()), "far_err": float(wrong[far].mean()),
       "near_err_occupied": float(wrong[~far & occ_y].mean()), "far_err_occupied": float(wrong[far & occ_y].mean()),
       "kinds_share_of_errors": {k: round(float(v.sum() / tot), 3) for k, v in kinds.items()},
       "kinds_near_far": {k: [int(v[~far].sum()), int(v[far].sum())] for k, v in kinds.items()},
       "per_true_class_err_%": {N[c]: [int((Y == c).sum()), round(100 * float(wrong[Y == c].mean()), 2)] for c in range(13)}}
cls_share = sorted(((N[c], float(wrong[Y == c].sum() / tot)) for c in range(13)), key=lambda x: -x[1])
out["class_share_of_errors_top5"] = [(a, round(b, 3)) for a, b in cls_share[:5]]
# per-board concentration: fraction of boards with 0 / 1 / 2 / >=3 wrong squares; and the board error floor if errors were independent per square
nw = wrong.sum(1)
out["wrong_per_board_hist"] = {"0": float((nw == 0).mean()), "1": float((nw == 1).mean()), "2": float((nw == 2).mean()), ">=3": float((nw >= 3).mean())}
out["independent_exact_if_sq_err_same"] = float((1 - wrong.mean()) ** 64)
tp = {}
for t in range(13):
    for pcl, cnt in zip(*np.unique(P[(Y == t) & wrong], return_counts=True)):
        tp[f"{N[t]}>{N[pcl]}"] = int(cnt)
out["top_confusions"] = dict(sorted(tp.items(), key=lambda x: -x[1])[:12])
json.dump(out, open(sys.argv[2], "w"), indent=1)
print(json.dumps(out, indent=1))
