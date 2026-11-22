"""Label everything captured on a day: every run folder gets a label.json written from its own logs, the ACT LeRobot
datasets get one label row per episode, and the day gets an index (runs/INDEX_<date>.csv) and a manifest.

Run label (runs/<run>/label.json, format "chess-bot run label v1"):
  run, kind (session | relocate_grab | yolo_grab | find_grab | wb_grab | test_grab | handeye_fit | play_dryrun),
  started (local time, from the folder name), source (which checkout's runs/ it is in), activity (what the session did,
  from its plans: game | relocate | hover | act_demos | handeye_capture | ...), session (mode, speed scale, robot colour),
  duration_s, plans [{t, name, ok, why}], aborts [{t, why}], outcome (completed | aborted: why | plan failed: why),
  game (human / robot moves, board checks), act (hover squares in order), pieces (what the cameras found, grab folders),
  files {name: bytes, frames, fps}, video_asset (the release asset holding the mp4s: git keeps everything else),
  notes (the docs/NOV21.md headings / lines that mention this run).
Episode labels (data/lerobot/local/<dataset>/meta/episode_labels.csv): episode_index, schedule_episode, round, piece,
  color, square, offset_5mm, knight_faces, neighbors, length_frames, duration_s, task, session_run, check. The recorder
  resumes at the dataset's next schedule row (episode k = CSV row k + 1, redos are not saved, no --episode used today);
  `check` says whether the IK hover targets of the session runs, in order with repeats (redos) collapsed, agree.

    A=../chess-bot-act-grasp-nov21
    python scripts/nov21/label_data.py --date 20261121 --runs runs $A/runs --schedule $A/docs/act_teleop/episode_schedule.csv \
        --datasets $A/data/lerobot/local/act_grasp_pilot=20261121_172547 \
                   $A/data/lerobot/local/act_grasp_v1=20261121_175546,20261121_183925
  (DATASET=RUNS: the recording sessions that fed the dataset, in order; their hover targets check the labels)
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import re
import time
from pathlib import Path

FORMAT = "chess-bot run label v1"
RIG = ("nov21 rig: stock SO-101 follower 'New', folding board 27.25 mm squares (rank 8 nearest the arm), "
       "C920 overhead, Sonix side ('diagonal', mounted on its side), global-shutter wrist camera")
KINDS = {"relocate": "relocate_grab", "yolo": "yolo_grab", "find": "find_grab", "wb": "wb_grab", "test": "test_grab",
         "handeye": "handeye_fit", "play": "play_dryrun"}


def _events(d: Path):
    out = []
    p = d / "events.jsonl"
    if p.exists():
        for line in p.read_text(errors="ignore").splitlines():
            try:
                out.append(json.loads(line))
            except ValueError:
                pass
    return out


def _last_t(d: Path, ev):
    t = max((e.get("t", 0.0) for e in ev), default=0.0)
    p = d / "joints.jsonl"
    if p.exists() and p.stat().st_size:
        with open(p, "rb") as f:          # the last joint sample is the end of the recording
            f.seek(max(0, p.stat().st_size - 4096))
            for line in f.read().decode(errors="ignore").splitlines()[::-1]:
                try:
                    t = max(t, float(json.loads(line)["t"]))
                    break
                except (ValueError, KeyError):
                    continue
    return round(t, 1)


def _video(p: Path):
    info = {"bytes": p.stat().st_size}
    try:
        import cv2
        c = cv2.VideoCapture(str(p))
        if c.isOpened() and c.get(cv2.CAP_PROP_FRAME_COUNT) > 0:
            info.update(frames=int(c.get(cv2.CAP_PROP_FRAME_COUNT)), fps=round(c.get(cv2.CAP_PROP_FPS), 2),
                        size=[int(c.get(cv2.CAP_PROP_FRAME_WIDTH)), int(c.get(cv2.CAP_PROP_FRAME_HEIGHT))])
        elif time.time() - p.stat().st_mtime < 120:
            info["readable"] = "still being recorded"
        else:
            info["readable"] = ("no: the recording process was killed, so the mp4 index (moov) was never written; "
                                "repairable with untrunc against a finished video from the same camera")
        c.release()
    except Exception:          # noqa: BLE001  (labels must not fail on a codec)
        pass
    return info


def _activity(ev, plans):
    kinds = {e.get("event") for e in ev}
    names = " ".join(p["name"] for p in plans)
    if kinds & {"human_move", "robot_choice", "board_check"}:
        return "game"
    if "hover_piece" in kinds:
        return "act_demos"
    if re.search(r"\bmove [a-h][1-8][a-h][1-8]", names):
        return "relocate"
    if "view pose" in names or "handeye" in names:
        return "handeye_capture"
    if "hover" in names:
        return "hover"
    if plans:
        return "arm_moves"
    return "no_motion"


def _notes(run, doc_lines):
    """docs/NOV21.md lines that mention the run, each with the heading it sits under."""
    out, head = [], ""
    for line in doc_lines:
        if line.startswith("## "):
            head = line[3:].strip()
        if run in line:
            s = line.strip().lstrip("-* ").strip()
            out.append(s if s.startswith(head) or line.startswith("## ") else f"[{head}] {s}")
    return out[:6]


def label_run(d: Path, source: str, doc_lines, asset_of=None):
    name = d.name
    m = re.match(r"(?:([a-z]+)_)?(\d{8})_(\d{6})$", name)
    prefix, day, hms = m.groups()
    lab = {"format": FORMAT, "run": name, "kind": KINDS.get(prefix, "session") if prefix else "session",
           "started": f"{day[:4]}-{day[4:6]}-{day[6:]} {hms[:2]}:{hms[2:4]}:{hms[4:]}", "source": source, "rig": RIG}
    ev = _events(d)
    if lab["kind"] == "session":
        s = next((e for e in ev if e.get("event") == "session"), {})
        plans = [dict(t=e.get("t"), name=e.get("name"), ok=e.get("ok"), why=e.get("why", "")) for e in ev if e.get("event") == "plan"]
        aborts = [dict(t=e.get("t"), why=e.get("why", "")) for e in ev if e.get("event") == "abort" and "why" in e]
        failed = [p for p in plans if p["ok"] is False]
        lab.update(session={"mode": s.get("mode"), "speed_scale": s.get("scale"), "robot_color": s.get("color")},
                   duration_s=_last_t(d, ev), activity=_activity(ev, plans), plans=plans, aborts=aborts,
                   outcome=("aborted: " + aborts[-1]["why"]) if aborts else ("plan failed: " + failed[-1]["why"]) if failed
                   else "completed" if plans else "no arm motion")
        ver = [dict(t=e.get("t"), ok=e.get("ok"), unexpected=e.get("unexpected"), missing=e.get("missing")) for e in ev if e.get("event") == "verify"]
        if ver:
            lab["verify"] = ver
        if lab["activity"] == "game":
            lab["game"] = {"moves": [dict(t=e.get("t"), side="human" if e["event"] == "human_move" else "robot", uci=e.get("move"))
                                     for e in ev if e.get("event") in ("human_move", "robot_choice")],
                           "board_checks": [dict(t=e.get("t"), what=e.get("what"), ok=e.get("ok"), mismatch=e.get("mismatch"))
                                            for e in ev if e.get("event") == "board_check"],
                           "robot_aborts": [dict(t=e.get("t"), move=e.get("move"), why=e.get("why")) for e in ev if e.get("event") == "robot_abort"]}
            if (d / "game.pgn").exists():
                lab["game"]["pgn"] = (d / "game.pgn").read_text().strip()
        if lab["activity"] == "act_demos":
            lab["act"] = {"hover_squares": [e.get("square") for e in ev if e.get("event") == "hover_piece"]}
        gh = next((e for e in ev if e.get("event") == "grasp_heights"), None)
        if gh:
            lab["grasp_heights_mm"] = {k: v for k, v in gh.items() if k not in ("t", "event")}
    if (d / "pieces.json").exists():
        try:
            lab["pieces"] = [f"{p.get('colour')} {p.get('piece')} {p.get('square')}" for p in json.loads((d / "pieces.json").read_text())]
        except ValueError:
            pass
    if (d / "game.pgn").exists() and "game" not in lab:
        lab["game"] = {"pgn": (d / "game.pgn").read_text().strip()}
    files = {}
    for p in sorted(d.iterdir()):
        if p.is_file() and p.name != "label.json":
            files[p.name] = _video(p) if p.suffix == ".mp4" else {"bytes": p.stat().st_size}
    lab["files"] = files
    if any(n.endswith(".mp4") for n in files):
        lab["video_asset"] = (asset_of or {}).get(name, "not uploaded yet")
    lab["notes"] = _notes(name, doc_lines)
    return lab


def label_dataset(ds: Path, schedule: Path, hover_runs):
    import pandas as pd
    rows = list(csv.DictReader(open(schedule)))
    eps = pd.concat([pd.read_parquet(f) for f in sorted(glob.glob(str(ds / "meta" / "episodes" / "*" / "*.parquet")))])
    fps = json.loads((ds / "meta" / "info.json").read_text())["fps"]
    squares = []                         # hover targets in order, repeats (redos) collapsed
    for sq in hover_runs:
        if not squares or squares[-1] != sq:
            squares.append(sq)
    out = []
    for _, e in eps.sort_values("episode_index").iterrows():
        k = int(e["episode_index"])
        r = rows[k]
        seen = squares[k] if k < len(squares) else None
        # b2 was renamed b3 in the schedule on 2026-11-21 (reach); a hover on b2 before that is the same row
        ok = seen is not None and (seen == r["square"] or {seen, r["square"]} == {"b2", "b3"})
        out.append(dict(episode_index=k, schedule_episode=int(r["episode"]), round=int(r["round"]), piece=r["piece"],
                        color=r["color"], square=r["square"], offset_5mm=r["offset_5mm"], knight_faces=r["knight_faces"],
                        neighbors=r["neighbors"], length_frames=int(e["length"]), duration_s=round(int(e["length"]) / fps, 2),
                        task="; ".join(e["tasks"]), session_run="",
                        check=f"IK hovered {seen}" + (" = schedule square" if ok else " != schedule square (CHECK)")))
    with open(ds / "meta" / "episode_labels.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0]))
        w.writeheader()
        w.writerows(out)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--date", default=time.strftime("%Y%m%d"))
    ap.add_argument("--runs", nargs="+", default=["runs"])
    ap.add_argument("--datasets", nargs="*", default=[])
    ap.add_argument("--schedule", default=None)
    ap.add_argument("--assets", default=None, help="JSON {run: release asset} (written by publish_data.py)")
    ap.add_argument("--doc", default="docs/NOV21.md")
    ap.add_argument("--index", default=None, help="default: runs/INDEX_<date>.csv")
    a = ap.parse_args()
    doc = Path(a.doc).read_text().splitlines() if Path(a.doc).exists() else []
    assets = json.loads(Path(a.assets).read_text()) if a.assets and Path(a.assets).exists() else {}
    index, act_hovers = [], {}
    for root in a.runs:
        rp = Path(root)
        source = f"{rp.resolve().parent.name}/{rp.name}"
        for d in sorted(rp.iterdir()):
            if not d.is_dir() or not re.match(rf"(?:[a-z]+_)?{a.date}_\d{{6}}$", d.name):
                continue
            if source.startswith("chess-bot-act-grasp") and not any(d.glob("*.mp4")) and (Path(a.runs[0]) / d.name).exists():
                continue                 # a copy of a nov21 run checked out with that branch: labelled where it was made
            lab = label_run(d, source, doc, assets)
            (d / "label.json").write_text(json.dumps(lab, indent=1) + "\n")
            if lab.get("activity") == "act_demos":
                act_hovers[d.name] = lab["act"]["hover_squares"]
            index.append(dict(run=lab["run"], source=source, kind=lab["kind"], started=lab["started"],
                              activity=lab.get("activity", ""), mode=(lab.get("session") or {}).get("mode", ""),
                              speed=(lab.get("session") or {}).get("speed_scale", ""), duration_s=lab.get("duration_s", ""),
                              outcome=lab.get("outcome", ""), moves=" ".join(m["uci"] for m in (lab.get("game") or {}).get("moves", [])),
                              pieces="; ".join(lab.get("pieces", [])[:8]), videos=sum(1 for n in lab["files"] if n.endswith(".mp4")),
                              video_asset=lab.get("video_asset", ""), note=(lab["notes"][0] if lab["notes"] else "")[:200]))
    idx = Path(a.index or Path(a.runs[0]) / f"INDEX_{a.date}.csv")
    with open(idx, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(index[0]))
        w.writeheader()
        w.writerows(index)
    print(f"{len(index)} runs labelled -> {idx}")
    for spec in a.datasets:
        ds, _, rr = spec.partition("=")      # DATASET_DIR=RUN[,RUN...]: the recording sessions that fed it, in order
        dsp, runs = Path(ds), [r for r in rr.split(",") if r]
        missing = [r for r in runs if r not in act_hovers]
        if missing:
            raise SystemExit(f"{dsp.name}: no act_demos session run {missing} under {a.runs}")
        hovers = [s for r in runs for s in act_hovers[r]]
        out = label_dataset(dsp, Path(a.schedule), hovers)
        for row in out:
            row["session_run"] = ",".join(runs)
        with open(dsp / "meta" / "episode_labels.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(out[0]))
            w.writeheader()
            w.writerows(out)
        print(f"{dsp.name}: {len(out)} episodes labelled ({', '.join(r['check'] for r in out)}) from runs {runs}")


if __name__ == "__main__":
    main()
