"""Discovery: lichess broadcasts (past, official) -> YouTube search for long stream videos of the same event.
  python discover.py tours N_PAGES            -> data/harvest/disc/tours.jsonl   (tour id, name, dates, tier, location, round ids)
  python discover.py search [MIN_TIER]        -> data/harvest/disc/cands.jsonl   (tour x youtube video >= 1.5 h with title overlap)
Sequential, polite (sleep between calls). Probing/ranking by frame content is probe.py."""
import json, os, re, subprocess, sys, time, urllib.parse, urllib.request
D = "data/harvest/disc"
COOKIES = "chromium:/home/andrew/snap/chromium/common/chromium/Default"
SKIP = re.compile(r"total chess|turkey bowl|candidates", re.I)
STOP = set("the of and de la el open round chess championship tournament 2025 2026 2024 live board games game final finals day".split())


def get(url):
    for _ in range(4):
        try:
            return json.load(urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": "chess-bot-research"}), timeout=30))
        except Exception:
            time.sleep(20)


def tours(npages):
    os.makedirs(D, exist_ok=True)
    seen = {json.loads(l)["id"] for l in open(f"{D}/tours.jsonl")} if os.path.exists(f"{D}/tours.jsonl") else set()
    with open(f"{D}/tours.jsonl", "a") as fo:
        for p in range(1, npages + 1):
            d = get(f"https://lichess.org/api/broadcast/top?page={p}")
            for e in d["past"]["currentPageResults"]:
                t = e["tour"]
                if t["id"] in seen:
                    continue
                seen.add(t["id"])
                full = get(f"https://lichess.org/api/broadcast/{t['id']}")
                time.sleep(1)
                if not full:
                    continue
                fo.write(json.dumps({"id": t["id"], "name": t["name"], "tier": t.get("tier"), "dates": t.get("dates"), "info": t.get("info", {}), "rounds": [r["id"] for r in full["rounds"]], "round_names": [r["name"] for r in full["rounds"]], "round_starts": [r.get("startsAt") for r in full["rounds"]], "url": t["url"]}) + "\n")
            fo.flush(); print("page", p, len(seen), flush=True); time.sleep(1)


def tours_q(queries):
    """curated name searches (lichess /api/broadcast/search) -> tours.jsonl, best pages first"""
    os.makedirs(D, exist_ok=True)
    seen = {json.loads(l)["id"] for l in open(f"{D}/tours.jsonl")} if os.path.exists(f"{D}/tours.jsonl") else set()
    with open(f"{D}/tours.jsonl", "a") as fo:
        for q in queries:
            d = get("https://lichess.org/api/broadcast/search?q=" + urllib.parse.quote(q))
            for e in (d or {}).get("currentPageResults", [])[:8]:
                t = e["tour"]
                if t["id"] in seen or not e.get("round", {}).get("finished", True):
                    continue
                seen.add(t["id"])
                full = get(f"https://lichess.org/api/broadcast/{t['id']}"); time.sleep(1)
                if full:
                    fo.write(json.dumps({"id": t["id"], "name": t["name"], "tier": t.get("tier"), "dates": t.get("dates"), "info": t.get("info", {}), "rounds": [r["id"] for r in full["rounds"]], "round_names": [r["name"] for r in full["rounds"]], "round_starts": [r.get("startsAt") for r in full["rounds"]], "url": t["url"]}) + "\n")
            fo.flush(); print(q, len(seen), flush=True); time.sleep(1)


def toks(s):
    return {w for w in re.findall(r"[a-z0-9]+", s.lower()) if w not in STOP and len(w) > 2}


def search(min_tier):
    ts = [json.loads(l) for l in open(f"{D}/tours.jsonl")]
    done = {json.loads(l)["tour"] for l in open(f"{D}/cands.jsonl")} if os.path.exists(f"{D}/cands.jsonl") else set()
    with open(f"{D}/cands.jsonl", "a") as fo:
        for t in ts:
            if t["id"] in done or (t["tier"] or 0) < min_tier or SKIP.search(t["name"]):
                continue
            q = re.sub(r"\s*\|.*$", "", t["name"]) + " live"
            r = subprocess.run(["yt-dlp", "--cookies-from-browser", COOKIES, "--no-update", "--flat-playlist", "--print", "%(id)s|%(title)s|%(channel)s|%(duration)s|%(view_count)s", f"ytsearch8:{q}"], capture_output=True, text=True)
            tk = toks(t["name"]); hits = []
            for l in r.stdout.splitlines():
                p = l.split("|")
                if len(p) < 5 or not p[3].isdigit():
                    continue
                vid, title, ch, dur = p[0], "|".join(p[1:-3]), p[-3], int(p[-2]) if p[-2].isdigit() else int(p[3])
                dur = int(p[-2]) if p[-2].isdigit() else 0
                ov = len(tk & toks(title))
                if dur >= 5400 and ov >= max(2, min(3, len(tk))) and not SKIP.search(title):
                    hits.append({"video": vid, "title": title, "channel": ch, "dur": dur, "overlap": ov})
            fo.write(json.dumps({"tour": t["id"], "name": t["name"], "hits": hits}) + "\n"); fo.flush()
            print(t["name"][:60], len(hits), flush=True); time.sleep(4)


if __name__ == "__main__":
    if sys.argv[1] == "q":
        tours_q(sys.argv[2].split(";"))
    elif sys.argv[1] == "tours":
        tours(int(sys.argv[2]))
    else:
        search(int(sys.argv[2]) if len(sys.argv) > 2 else 3)
