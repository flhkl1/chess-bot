"""Merge results/ik_chess/imaging_raw/*.json into ik_chess/assets/imaging_poses.json and print the occlusion table."""
import glob, json
from pathlib import Path
R = Path(__file__).resolve().parents[2]
tab = {}
for f in sorted(glob.glob(str(R / "results/ik_chess/imaging_raw/*.json"))):
    try:
        v = json.loads(open(f).read().strip().splitlines()[-1])
    except Exception:
        continue
    tab[f"{v['arm']}|{v['square']*1000:.1f}|{v['border']*1000:.0f}"] = v
json.dump(tab, open(R / "ik_chess/ik_chess/assets/imaging_poses.json", "w"), indent=1)
print("| arm | square mm | border mm | squares partly occluded | fully occluded |")
print("|---|---|---|---|---|")
for k, v in tab.items():
    print(f"| {v['arm']} | {v['square']*1000:.1f} | {v['border']*1000:.0f} | {v['partly']:.1f}% | {v['fully']:.1f}% |")
