"""Grasp-demo dataset specs for the collection app (collect_app.py): what to record, how to judge a demo, where it goes.

A spec is a JSON file in docs/act_teleop/datasets/<name>.json. Either it points at an existing schedule (the
protocol's round 1 = act_grasp_v1.json), or it lists factors and design() builds a balanced schedule next to it
(<name>_schedule.csv, the same columns as docs/act_teleop/episode_schedule.csv):

  {"name": "knights_far", "title": "...", "repo_id": "local/knights_far", "round": 1, "order": "half-first",
   "factors": {"pieces": ["knight"], "colors": ["white", "black"], "squares": ["b3", "g2"],
               "offsets": ["center", "left", "right"], "neighbors": ["left+right", "none"],
               "knight_faces": ["toward arm", "away from arm"], "repeats": 2},
   "episode_s": 20, "judge": {"lift_mm": 25, "still_s": 1.0, "min_s": 3.0}}
"""

import collections
import itertools
import json
import random
import re
from pathlib import Path

import schedule as S

ROOT = Path(__file__).resolve().parents[3]
SPEC_DIR = ROOT / "docs" / "act_teleop" / "datasets"
JUDGE = {"lift_mm": 25.0, "still_s": 1.0, "min_s": 3.0}
CHOICES = {"pieces": S.PIECES, "colors": S.COLORS, "offsets": S.OFFSETS, "neighbors": S.NEIGHBORS,
           "knight_faces": S.FACING}
NAME = re.compile(r"^[a-z0-9][a-z0-9_-]{0,47}$")


def design(pieces, colors, squares, offsets, neighbors, knight_faces=None, repeats=1, seed=180):
    """Every piece x colour x offset x neighbours combination `repeats` times, in blocks of one piece and colour (shuffled
    inside a block); squares assigned greedily so (piece, square), (square, offset) and (square, neighbours) stay
    balanced, as schedule.generate() does for the protocol; knights cycle through `knight_faces`. Round 1, CSV columns."""
    rng = random.Random(seed)
    facings = list(knight_faces or S.FACING)
    psq, sqoff, sqn = collections.Counter(), collections.Counter(), collections.Counter()
    rows, ep = [], 1
    for piece in pieces:
        for color in colors:
            combos = list(itertools.product(offsets, neighbors)) * repeats
            rng.shuffle(combos)
            faces = (facings * len(combos))[:len(combos)]
            rng.shuffle(faces)
            for k, (off, nb) in enumerate(combos):
                sq = min(squares, key=lambda s: (psq[piece, s], sqoff[s, off], sqn[s, nb], rng.random()))
                psq[piece, sq] += 1
                sqoff[sq, off] += 1
                sqn[sq, nb] += 1
                rows.append({"episode": ep, "round": 1, "piece": piece, "color": color, "square": sq, "offset_5mm": off,
                             "knight_faces": faces[k] if piece == "knight" else "", "neighbors": nb, "done": ""})
                ep += 1
    return rows


def check_factors(f):
    """A list of problems with a factors dict (empty = fine)."""
    out = []
    for key, allowed in CHOICES.items():
        vals = f.get(key) or ([] if key != "knight_faces" else allowed)
        if key != "knight_faces" and not vals:
            out.append(f"choose at least one of {key}")
        bad = [v for v in vals if v not in allowed]
        if bad:
            out.append(f"unknown {key}: {bad}")
    sq = f.get("squares") or []
    if not sq:
        out.append("choose at least one square")
    if any(not re.fullmatch(r"[a-h][1-8]", s) for s in sq):
        out.append("squares are a1..h8")
    if not 1 <= int(f.get("repeats", 1)) <= 10:
        out.append("repeats is 1..10")
    return out


def spec_path(name):
    return SPEC_DIR / f"{name}.json"


def load_spec(name):
    return json.loads(spec_path(name).read_text())


def list_specs():
    return [json.loads(p.read_text()) for p in sorted(SPEC_DIR.glob("*.json"))]


def spec_rows(spec):
    """The spec's schedule rows (its round only)."""
    path = ROOT / spec.get("schedule", f"docs/act_teleop/datasets/{spec['name']}_schedule.csv")
    rows = S.load(path)
    return [r for r in rows if spec.get("round") is None or r["round"] == spec["round"]]


def create_spec(name, title, factors, judge=None, episode_s=20.0, order="half-first", seed=180, write=True):
    """Build (and with write=True save) a spec + its generated schedule. Returns (spec, rows); raises ValueError."""
    if not NAME.match(name or ""):
        raise ValueError("name: lower-case letters, digits, - and _ (max 48)")
    if write and spec_path(name).exists():
        raise ValueError(f"a dataset named {name} already exists")
    problems = check_factors(factors)
    if problems:
        raise ValueError("; ".join(problems))
    f = {k: factors[k] for k in ("pieces", "colors", "squares", "offsets", "neighbors")}
    f["knight_faces"] = factors.get("knight_faces") or S.FACING
    f["repeats"] = int(factors.get("repeats", 1))
    rows = design(f["pieces"], f["colors"], f["squares"], f["offsets"], f["neighbors"], f["knight_faces"],
                  f["repeats"], seed)
    sched = f"docs/act_teleop/datasets/{name}_schedule.csv"
    spec = {"name": name, "title": title or name, "repo_id": f"local/{name}", "schedule": sched, "round": 1,
            "order": order, "episode_s": float(episode_s), "judge": {**JUDGE, **(judge or {})}, "factors": f,
            "seed": seed}
    if write:
        S.write_csv(rows, ROOT / sched, S.FIELDS)
        spec_path(name).write_text(json.dumps(spec, indent=1) + "\n")
    return spec, rows
