"""Add jaw_mu (the sim jaw friction of the run) to the ply_labels.json of dataset parts already uploaded to Drive, and a meta/provenance.json
next to it. Used once for the exports shipped before the label existed (all were generated at mu 2.2).

  python stamp_drive.py --mu 2.2 --dest chess_pi05/ikteach/v1_pin23dd
"""
import argparse
import json
import subprocess
import tempfile
from pathlib import Path


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--mu", type=float, default=2.2)
    ap.add_argument("--dest", default="chess_pi05/ikteach/v1_pin23dd")
    a = ap.parse_args(argv)
    R = ["rclone", "--drive-shared-with-me"]
    parts = [l.split()[-1] for l in subprocess.run(R + ["lsf", f"Pathfinder:{a.dest}", "--dirs-only"], capture_output=True, text=True).stdout.split("\n") if l.strip()]
    for p in parts:
        p = p.rstrip("/")
        remote = f"Pathfinder:{a.dest}/{p}/meta"
        (Path.home() / ".cache" / "claude-scratch").mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=str(Path.home() / ".cache" / "claude-scratch")) as td:
            r = subprocess.run(R + ["copyto", f"{remote}/ply_labels.json", f"{td}/ply_labels.json"], capture_output=True, text=True)
            if r.returncode:
                print(p, "no ply_labels.json:", r.stderr[-100:])
                continue
            d = json.load(open(f"{td}/ply_labels.json"))
            d["jaw_mu"] = a.mu
            for e in d["episodes"].values():
                e["jaw_mu"] = a.mu
            for g in d.get("games", {}).values():
                g["jaw_mu"] = a.mu
            json.dump(d, open(f"{td}/ply_labels.json", "w"), indent=1)
            json.dump(dict(ik_pin_commit=d.get("ik_pin_commit"), jaw_mu=[a.mu], note="stamped after export; generated at the original foam-jaw friction", filter=d.get("filter")), open(f"{td}/provenance.json", "w"), indent=1)
            for f in ("ply_labels.json", "provenance.json"):
                subprocess.run(R + ["copyto", f"{td}/{f}", f"{remote}/{f}"], check=True)
        print("stamped", p, flush=True)


if __name__ == "__main__":      # importing this module must never touch Drive (cb-5jmx)
    main()
