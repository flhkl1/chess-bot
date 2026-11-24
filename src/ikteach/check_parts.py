"""A game exported as PART jobs must equal the same game exported by one job: same episodes in the same order (ply, frames, game_episode_index),
the same first and last frame hashes (sha256 of the raw overhead+wrist frame as rendered, before encoding), identical provenance across parts,
and the same total frame count in LeRobot's info.json.

  python check_parts.py --single <dir> [<dir> ...] --parts <dir> <dir> ...
"""
import argparse
import json
import sys
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--single", nargs="+", type=Path, required=True)
ap.add_argument("--parts", nargs="+", type=Path, required=True)
a = ap.parse_args()


def load(dirs):
    eps, prov, frames = [], [], 0
    for d in dirs:
        L = json.load(open(d / "meta" / "ply_labels.json"))
        for k in sorted(L["episodes"], key=int):
            eps.append(L["episodes"][k])
        pv = json.load(open(d / "meta" / "provenance.json"))
        prov.append({k: pv.get(k) for k in ("ik_pin_commit", "jaw_mu", "noslip_iterations", "wrist_mount", "hold_oracle")})
        frames += json.load(open(d / "meta" / "info.json"))["total_frames"]
    return eps, prov, frames


se, sp, sf = load(a.single)
pe, pp, pf = load(a.parts)
ok = True


def check(name, cond, detail=""):
    global ok
    ok &= bool(cond)
    print(("PASS " if cond else "FAIL ") + name, detail)


check("episode count", len(se) == len(pe), f"single {len(se)} / parts {len(pe)}")
check("episodes in the same order (ply, frames, game_episode_index)", [(e["ply"], e["frames"], e["game_episode_index"]) for e in se] == [(e["ply"], e["frames"], e["game_episode_index"]) for e in pe])
check("first episode frame hashes", se and pe and se[0]["frame_sha256"] == pe[0]["frame_sha256"], f"{se[0]['frame_sha256']} vs {pe[0]['frame_sha256']}")
check("last episode frame hashes", se and pe and se[-1]["frame_sha256"] == pe[-1]["frame_sha256"], f"{se[-1]['frame_sha256']} vs {pe[-1]['frame_sha256']}")
check("every episode's hashes", [e["frame_sha256"] for e in se] == [e["frame_sha256"] for e in pe])
check("provenance identical across parts and equal to the single export", all(p == sp[0] for p in sp + pp), str(pp[0]))
check("total frames in info.json", sf == pf, f"{sf} vs {pf}")
sys.exit(0 if ok else 1)
