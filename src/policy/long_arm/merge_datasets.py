#!/usr/bin/env python3
"""Merge several vla-chess sim datasets (one per board/border setting) into one LeRobot v3 dataset, with their sidecars.

  python src/policy/long_arm/merge_datasets.py --out <root>/local/king_reach_ext_mix  <rootA> <rootB> ...

`aggregate_datasets` (lerobot) concatenates data, videos and stats; the vla-chess sidecars are merged here: meta/outcomes.json and
meta/moves.json (episode indices offset), meta/sim.json (the per-part configs listed under "parts"). Each root is a dataset directory
(containing meta/, data/, videos/).
"""
import argparse
import json
from pathlib import Path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("roots", nargs="+")
    ap.add_argument("--out", required=True, help="output dataset root (must not exist)")
    a = ap.parse_args()
    from lerobot.datasets.aggregate import aggregate_datasets
    roots = [Path(r) for r in a.roots]
    out = Path(a.out)
    if out.exists():
        raise SystemExit(f"{out} exists: a dataset is never regenerated in place")
    ids = [f"local/merge_part{i}" for i in range(len(roots))]
    aggregate_datasets(ids, "local/" + out.name, roots=roots, aggr_root=out)
    offset, outcomes, moves, parts = 0, {}, {}, []
    for r in roots:
        n = json.loads((r / "meta" / "info.json").read_text())["total_episodes"]
        oc = json.loads((r / "meta" / "outcomes.json").read_text())
        for k, v in oc["outcomes"].items():
            outcomes[str(int(k) + offset)] = v
        mv = json.loads((r / "meta" / "moves.json").read_text())
        if isinstance(mv, dict):
            body = mv.get("moves", mv)
            for k, v in body.items():
                moves[str(int(k) + offset)] = v
        parts.append({"root": str(r), "episodes": n, "offset": offset,
                      "sim": json.loads((r / "meta" / "sim.json").read_text())})
        offset += n
    (out / "meta" / "outcomes.json").write_text(json.dumps({"outcomes": outcomes}, indent=1))
    (out / "meta" / "moves.json").write_text(json.dumps({"moves": moves}, indent=1))
    (out / "meta" / "sim.json").write_text(json.dumps({"parts": parts}, indent=1))
    print(f"merged {len(roots)} datasets, {offset} episodes -> {out}")


if __name__ == "__main__":
    main()
