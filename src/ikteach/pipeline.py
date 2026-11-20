"""Pipeline daemon: for every finished game trace, chain audit (HEAD arbiter) -> touch metrics -> per-game export, by submitting dibs jobs and
polling their state; the shipper (ship_exports.sh) then uploads, verifies and deletes each export. Nothing waits on a human or an agent.

State is kept in data/ikteach/pipeline_state.json (per game: stage, job id, tries); a failed or cancelled job is resubmitted up to 3 times
(an export resubmit first deletes the failed export's partial output). Games listed in SKIP are already handled.

  python pipeline.py [--chunks chunk03 chunk05 chunk06 chunk08 chunk09] [--every 60]
"""
import argparse
import json
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

R = Path(__file__).resolve().parents[2]
D = R / "data" / "ikteach"
PY = "/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python"
STATE = D / "pipeline_state.json"
SKIP = {"chunk05/g010", "chunk05/g012", "chunk05/g014"}   # exported and shipped by hand (g011, g013, g015 failed and go through the pipeline)


def sh(cmd):
    return subprocess.run(cmd, capture_output=True, text=True).stdout


def submit(args):
    out = sh(["dibs", "submit", "--retry"] + args)
    m = re.search(r"Job (\d+)", out)
    return int(m.group(1)) if m else None


def job_state(jid):
    m = re.search(r"queued|running|done|failed|cancelled", sh(["dibs", "show", str(jid)]).splitlines()[0] if jid else "")
    return m.group(0) if m else "unknown"


def pin_root(pre):
    """The extracted pin directory (data/ikteach/pin*) whose PIN_COMMIT.txt starts with the game's recorded pin commit."""
    pj = json.load(open(str(pre) + "_perturb.json")) if Path(str(pre) + "_perturb.json").exists() else {}
    want = (pj.get("pin_commit") or "")[:8]
    for d in sorted(D.glob("pin*")):
        f = d / "PIN_COMMIT.txt"
        if want and f.exists() and f.read_text().startswith(want):
            return d
    return D / "pin"


def wrist_hw(pre):
    """IK_WRIST_HW the game was played with: its wrist frames must be rendered with the same camera mount."""
    pj = json.load(open(str(pre) + "_perturb.json")) if Path(str(pre) + "_perturb.json").exists() else {}
    return str((pj.get("wrist_mount") or {}).get("ik_wrist_hw", "0"))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--chunks", nargs="+", default=["chunk03", "chunk05", "chunk06", "chunk08", "chunk09"])
    ap.add_argument("--every", type=int, default=60)
    ap.add_argument("--max-exports", type=int, default=1, help="exports in flight; 2 only while nothing of anyone else is waiting in dibs")
    ap.add_argument("--max-small", type=int, default=4, help="audit + touch jobs in flight")
    a = ap.parse_args()
    st = json.load(open(STATE)) if STATE.exists() else {}
    while True:
        changed = False
        for ch in a.chunks:
            for tr in sorted((D / ch).glob("*.trace.npz")):
                g = tr.name.split(".")[0]
                key = f"{ch}/{g}"
                pre = D / ch / g
                if key in SKIP or time.time() - tr.stat().st_mtime < 90 or not Path(str(pre) + "_log.json").exists():
                    continue
                s = st.setdefault(key, dict(stage="new", job=None, tries=0))
                if s["stage"] == "complete" or s["stage"] == "gave_up":
                    continue
                if s["stage"] in ("audit", "touch", "export"):          # a job is in flight: poll it (audited / touched games are waiting for a free slot)
                    stt = job_state(s["job"])
                    if stt in ("queued", "running", "unknown"):
                        continue
                    if stt == "done":
                        s["stage"] = {"audit": "audited", "touch": "touched", "export": "complete"}[s["stage"]]
                        s["tries"] = 0
                        changed = True
                        print(f"{time.strftime('%H:%M')} {key}: {s['stage']}", flush=True)
                        continue
                    s["tries"] += 1                                         # failed / cancelled: resubmit the same stage
                    s["stage"] = {"audit": "new", "touch": "audited", "export": "touched"}[s["stage"]]
                    print(f"{time.strftime('%H:%M')} {key}: job {s['job']} {stt}, retry {s['tries']}", flush=True)
                    if s["tries"] > 3:
                        s["stage"] = "gave_up"
                        print(f"{time.strftime('%H:%M')} {key}: GAVE UP", flush=True)
                        changed = True
                        continue
                small = sum(1 for v in st.values() if v["stage"] in ("audit", "touch"))
                if s["stage"] in ("new", "audited") and small >= a.max_small:
                    continue                                                  # at most a few small jobs in the queue at once
                if s["stage"] == "new":
                    s["job"] = submit(["--cpus", "1", "--mem", "1800M", "--time", "5m", "--name", f"audit-{ch}-{g}", "--", PY, str(R / "src/ikteach/audit_games.py"),
                                       "--arbiter-root", str(D / "arbiter_head"), "--prefix", str(pre)])
                    s["stage"] = "audit"
                elif s["stage"] == "audited":
                    s["job"] = submit(["--cpus", "1", "--mem", "1200M", "--time", "5m", "--name", f"touch-{ch}-{g}", "--", PY, str(R / "src/ikteach/touch_games.py"),
                                       "--ik-root", str(pin_root(pre) / "ik_chess"), "--prefix", str(pre)])
                    s["stage"] = "touch"
                elif s["stage"] == "touched":
                    if (D / "HOLD_EXPORTS").exists():
                        continue                                              # exports of jaw-mu 2.2 games are on hold; audit and touch go on
                    n_exp = sum(1 for v in st.values() if v["stage"] == "export")
                    others_waiting = any(" queued " in l and "chess-bot-ikvla" not in l for l in sh(["dibs", "queue"]).splitlines())
                    if n_exp >= (a.max_exports if others_waiting else a.max_exports + 1):
                        continue                                              # throttle: exports ask for 8 GB each
                    for p in D.glob(f"ds_{ch}_{g}_p*"):
                        shutil.rmtree(p, ignore_errors=True)                  # partial output of a failed export
                    s["job"] = submit(["-p", "2", "--cpus", "2", "--mem", "7500M", "--vram", "700M", "--time", "60m", "--name", f"export-{ch}-{g}", "--", "env", "MUJOCO_GL=egl", f"IK_WRIST_HW={wrist_hw(pre)}", PY,
                                       str(R / "src/ikteach/export_lerobot.py"), "--ik-root", str(pin_root(pre) / "ik_chess"), "--prefix", str(pre),
                                       "--out", str(D / f"ds_{ch}_{g}"), "--workers", "1", "--crf", "38", "--part-size", "25"])
                    s["stage"] = "export"
                changed = True
                print(f"{time.strftime('%H:%M')} {key}: submitted {s['stage']} job {s['job']}", flush=True)
        if changed:
            json.dump(st, open(STATE, "w"), indent=1)
        time.sleep(a.every)


if __name__ == "__main__":
    main()
