"""Simulated views from the overhead camera chosen by overhead_pose, and top-down layout diagrams.
Env: BOARD_CELL, BOARD_NEAR, BOARD_BORDER, KING_MM must match the pose (geom.py). python render_overhead.py POSE.json OUT_PREFIX"""
import json
import sys
from pathlib import Path

import cv2
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from geom import BORDER_MM, BOARD_CY, BOARD_TOP, CELL, K, Cam, uv_to_world
from render import build_scene, occlusion

POS = json.load(open("results/pieces/camera/positions.json"))


def quad(cam, u0, v0, u1, v1, z=BOARD_TOP):
    p, _ = cam.proj(uv_to_world(np.array([u0, u1, u1, u0], float), np.array([v0, v0, v1, v1], float), z))
    return np.round(p / 2 * 16).astype(np.int32)


def render(pose, king, out):
    cam = Cam(pose["eye_mm"], pose["look_at_mm"])
    img = np.full((360, 640, 3), 70, np.uint8)
    b = BORDER_MM / CELL
    cv2.fillConvexPoly(img, quad(cam, -b, -b, 8 + b, 8 + b, BOARD_TOP), (60, 90, 135), shift=4)           # border (BGR brown)
    for r in range(8):
        for f in range(8):
            cv2.fillConvexPoly(img, quad(cam, f, r, f + 1, r + 1), (200, 225, 235) if (f + r) % 2 else (70, 110, 150), shift=4)
    pos = next(p for p in POS if len(p["pieces"]) >= 28)
    items = build_scene([tuple(p) for p in pos["pieces"]], king)
    res = occlusion(items, cam, K)
    order = sorted(range(len(items)), key=lambda i: -np.hypot(items[i]["xy"][0] - cam.C[0], items[i]["xy"][1] - cam.C[1]))
    for i in order:
        m = res[i]["mask"] > 0
        white = items[i]["ch"].isupper()
        img[m] = (225, 235, 240) if white else (45, 45, 55)
        cnt, _ = cv2.findContours(m.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(img, cnt, -1, (20, 20, 20) if white else (200, 200, 200), 1)
    for m_ in (0.05,):
        cv2.rectangle(img, (int(640 * m_), int(360 * m_)), (int(640 * (1 - m_)), int(360 * (1 - m_))), (0, 200, 255), 1)
    cv2.putText(img, f"{CELL:g} mm squares, {BORDER_MM:g} mm border, king {king:g} mm; eye {pose['eye_mm']}", (6, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1)
    cv2.putText(img, f"tilt {pose['tilt_deg']} deg; px/sq min {pose['metrics']['px_min']:.0f}; yellow box = 5% margin", (6, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.38, (255, 255, 255), 1)
    cv2.imwrite(out, img)


def layout(pose, swept, out, title):
    fig, ax = plt.subplots(figsize=(7.4, 7.6))
    sp = np.load(swept)["pts"].astype(float)
    sp[:, 1] -= 38.8                      # swept points are in the arm-base frame; plots are in the pan-axis frame
    ax.scatter(sp[::3, 0], sp[::3, 1], s=2, color="#fbb6b6", label="arm working volume (sampled)")
    h = 4 * CELL + BORDER_MM
    ax.add_patch(plt.Rectangle((-h, BOARD_CY - h), 2 * h, 2 * h, color="#7a5a3a", zorder=2))
    for i in range(8):
        for j in range(8):
            ax.add_patch(plt.Rectangle((-4 * CELL + i * CELL, BOARD_CY - 4 * CELL + j * CELL), CELL, CELL, color="#e2d6bf" if (i + j) % 2 else "#8a6d4b", zorder=3))
    ax.add_patch(plt.Rectangle((-45, -45), 90, 90, color="#4a5568", zorder=4)); ax.text(0, -52, "arm base", ha="center", va="top", fontsize=8)
    ex, ey, ez = pose["eye_mm"]
    ax.scatter([ex], [ey], s=120, marker="o", color="#dd6b20", edgecolor="black", zorder=6, label=f"overhead lens z={ez:.0f}")
    tgt = pose["look_at_mm"]
    ax.annotate("", xy=(ex + (tgt[0] - ex) * 0.35, ey + (tgt[1] - ey) * 0.35), xytext=(ex, ey), arrowprops=dict(arrowstyle="->", color="#dd6b20", lw=2), zorder=5)
    pb = pose["mount"]["pole_base_xy_mm"]
    ax.plot([pb[0], ex], [pb[1], ey], color="#744210", lw=3, zorder=5, label="boom"); ax.scatter([pb[0]], [pb[1]], s=60, marker="s", color="#744210", zorder=6, label="pole base")
    kx, ky = 116, 31
    ax.scatter([kx], [ky - 38.8], s=100, marker="*", color="#718096", edgecolor="black", zorder=6, label="Kripner's lens (116, -7.8)")
    lim = max(500, 1.9 * h)
    ax.set_xlim(-lim, lim); ax.set_ylim(-160, BOARD_CY + h + 140); ax.set_aspect("equal")
    ax.set_xlabel("x (mm): robot's LEFT <- 0 -> robot's RIGHT (a-file side)"); ax.set_ylabel("y (mm, away from the arm)")
    ax.set_title(title, fontsize=10); ax.legend(fontsize=7, loc="lower right")
    fig.tight_layout(); fig.savefig(out); plt.close(fig)


if __name__ == "__main__":
    pose = json.load(open(sys.argv[1]))
    from geom import KING_MM
    render(pose, KING_MM, sys.argv[2] + "_view.png")
    if len(sys.argv) > 3:
        layout(pose, sys.argv[3], sys.argv[2] + "_layout.png", f"{CELL:g} mm squares, {BORDER_MM:g} mm border")
