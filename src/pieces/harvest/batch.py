"""Sequential batch of videos: pair each stream video with its lichess round(s) by the round number in the title, run run_video.py (dense --scan), delete the scan frames.
  python batch.py PASS [--only EVENT]   pass k takes the k-th video of every event (breadth first: distinct sets before more volume)
Events are defined in EVENTS (tours = lichess broadcast ids, title regex picks the videos from data/harvest/disc/cands2.jsonl)."""
import json, os, re, shutil, subprocess, sys, time, urllib.request
PY = "/home/andrew/berkeley/cs180/final_project/chess-bot/.venv/bin/python"
TOURS = {}
for l in open("data/harvest/disc/tours.jsonl"):
    t = json.loads(l); TOURS[t["id"]] = t
EV = json.load(open("data/harvest/disc/events.json"))  # [{key, label, tours[], title_re, bad_re?, angle?}]
RN = re.compile(r"\b(?:round|ronda|runde|day|rd\.?)\s*(\d+)|(?:^|\s)r(\d+)\b", re.I)


def rounds_for(ev, n):
    out = []
    for tid in ev["tours"]:
        t = TOURS.get(tid)
        if not t:
            continue
        for rid, nm in zip(t["rounds"], t["round_names"]):
            m = re.search(r"(?:round|game|day|rd)\s*(\d+)", nm, re.I)
            if m and int(m.group(1)) == n:
                out.append(rid)
    return out


def videos(ev):
    vs = []
    seen = set()
    for l in open("data/harvest/disc/cands2.jsonl"):
        r = json.loads(l)
        if r["video"] in seen or not re.search(ev["title_re"], r["title"], re.I) or (ev.get("bad_re") and re.search(ev["bad_re"], r["title"], re.I)):
            continue
        seen.add(r["video"])
        m = RN.search(r["title"])
        n = int(m.group(1) or m.group(2)) if m else None
        if ev.get("allrounds"):  # small events: give the aligner every round (game switching handles it)
            rs = [rid for tid in ev["tours"] for rid in TOURS[tid]["rounds"]]; n = n or len(vs) + 1
        elif n is None and ev.get("allrounds_fallback"):
            rs = [rid for tid in ev["tours"] for rid in TOURS[tid]["rounds"]]; n = len(vs) + 1
        elif n is None:
            continue
        else:
            rs = rounds_for(ev, n)
        if rs:
            vs.append((n, r, rs))
    vs.sort(key=lambda x: x[0])
    # spread: take middle rounds first (full-length classical rounds, mid-event), then the rest
    mid = len(vs) // 2
    order = sorted(range(len(vs)), key=lambda i: (abs(i - mid), i))
    return [vs[i] for i in order]


if __name__ == "__main__":
    k = int(sys.argv[1]); only = sys.argv[sys.argv.index("--only") + 1] if "--only" in sys.argv else None
    log = open("data/harvest/disc/batch.log", "a"); jobs = []
    want = sys.argv[sys.argv.index("--videos") + 1].split(",") if "--videos" in sys.argv else None
    plan = []
    if want:
        for v in want:
            for ev in EV:
                hit = [x for x in videos(ev) if x[1]["video"] == v]
                if hit:
                    plan.append((ev, hit[0])); break
    else:
        for ev in EV:
            if only and ev["key"] != only:
                continue
            vs = videos(ev)
            if k < len(vs):
                plan.append((ev, vs[k]))
    for ev, (n, r, rs) in plan:
        v = r["video"]
        if os.path.exists(f"data/harvest/reads/{v}_acc.jsonl"):
            continue
        base = [PY, "src/pieces/harvest/run_video.py", "--video", v, "--rounds", ",".join(rs), "--source", ev["key"], "--split", "train", "--group", ev["key"], "--set", ev["label"], "--dur", str(r["dur"]), "--start", "120", "--step", "10", "--scan", "--note", f"{r['channel']}: {r['title'][:80]}"]
        jobs[:] = [j for j in jobs if j[1].poll() is None]
        while len(jobs) >= 3:
            time.sleep(20); jobs[:] = [j for j in jobs if j[1].poll() is None]
        p = subprocess.run(base + ["--stage", "fetch"], capture_output=True, text=True)
        if p.returncode:
            log.write(json.dumps({"event": ev["key"], "video": v, "fetch_rc": p.returncode, "tail": (p.stdout + p.stderr)[-300:]}) + "\n"); log.flush(); shutil.rmtree(f"data/harvest/scan/{v}", ignore_errors=True); time.sleep(60); continue
        lg = open(f"data/harvest/disc/run_{v}.log", "w")
        jobs.append((v, subprocess.Popen(base + ["--stage", "rest", "--cleanup"], stdout=lg, stderr=subprocess.STDOUT)))
        log.write(json.dumps({"event": ev["key"], "video": v, "round": n, "fetched": True}) + "\n"); log.flush()
        print(ev["key"], v, "fetched, read/align running", flush=True)
        time.sleep(30)
    for v, pr in jobs:
        pr.wait()
