#!/usr/bin/env python
"""Local labelling server. Usage: server.py [queue.jsonl] [answers.jsonl] [--port 8765]"""
import hashlib, json, sys, time, threading, re
from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
from pathlib import Path
from urllib.parse import urlparse, parse_qs
import cv2, numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent  # repo root
S = 140  # px per square in the crop
FRAME_MAX = 1100
LETTERS = ".PNBRQKpnbrqk"


class State:
    def __init__(self, qpath, apath):
        self.qpath, self.apath = Path(qpath), Path(apath)
        self.items = [json.loads(l) for l in self.qpath.read_text().splitlines() if l.strip()]
        self.by_qid = {it["qid"]: it for it in self.items}
        self.answers = {}  # qid -> {"answer", "ts"}
        if self.apath.exists():
            for l in self.apath.read_text().splitlines():
                if l.strip():
                    self._apply(json.loads(l))
        self.lock = threading.Lock()
        self.cache = {}
        # per-queue token: queues reuse qids (lr00_00 ...), so image URLs and answers must carry it or a cached crop / stale tab of another queue is taken for this one
        qp = self.qpath.resolve(); self.v = hashlib.sha1(f"{qp}|{qp.stat().st_mtime_ns}|{qp.stat().st_size}".encode()).hexdigest()[:8]

    def _apply(self, a):
        if a.get("answer") is None:
            self.answers.pop(a["qid"], None)
        else:
            self.answers[a["qid"]] = a

    def answer(self, qid, ans, mode=None):
        if qid not in self.by_qid:
            raise KeyError(qid)
        if ans is not None and ans not in ("cant", "bad") and not (isinstance(ans, int) and 0 <= ans <= 12):
            raise ValueError(ans)
        rec = {"qid": qid, "answer": ans, "ts": time.time()}
        if mode:
            rec["mode"] = mode  # e.g. "accept_all": human accepted every model guess of the board in one action
        with self.lock:
            self.apath.parent.mkdir(parents=True, exist_ok=True)
            with open(self.apath, "a") as f:
                f.write(json.dumps(rec) + "\n")
            self._apply(rec)

    NAMES = {"quad": "Quadruple check", "lr": "LeRobot batch 1", "cc12": "Wikimedia Commons batch 1", "nlc": "LaCrosse batch", "lr2": "LeRobot batch 2", "cc2": "Wikimedia Commons batch 2",
             "review1": "Review: your labels vs the model", "triple": "Triple check", "review2": "Review of the new reader"}

    def summary(self):
        a = self.answers; ts = sorted(x["ts"] for x in a.values()); total = len(self.items)
        work = sum(min(b - c, 120) for c, b in zip(ts, ts[1:]))  # gaps over 2 minutes are breaks
        key = self.qpath.parent.name.replace("queue_", "")
        out = dict(done=bool(total) and len(a) == total, name=self.NAMES.get(key, key), squares=total, boards=len({i["image"] for i in self.items}), answered=len(a),
                   elapsed_s=(ts[-1] - ts[0]) if ts else 0, working_s=work, cant=sum(1 for x in a.values() if x["answer"] == "cant"), bad=sum(1 for x in a.values() if x["answer"] == "bad"))
        rv = {"confirmed": 0, "changed": 0}
        if any("user_label" in i for i in self.items):
            for i in self.items:
                x = a.get(i["qid"])
                if x and isinstance(x["answer"], int): rv["confirmed" if x["answer"] == i["user_label"] else "changed"] += 1
            out["review"] = rv
        elif any("first_label" in i for i in self.items):
            rv = {"kept_2nd": 0, "back_to_1st": 0, "other": 0}
            for i in self.items:
                x = a.get(i["qid"])
                if x and isinstance(x["answer"], int): rv["kept_2nd" if x["answer"] == i.get("second") else "back_to_1st" if x["answer"] == i["first_label"] else "other"] += 1
            out["review"] = rv
        tot = dict(boards=0, pieces=0, queens=0, kings=0, bishops=0)
        for f in sorted((ROOT / "dataset/manifests").glob("*_human_labelled.jsonl")):
            for l in f.read_text().splitlines():
                if l.strip():
                    lab = json.loads(l)["labels"]; tot["boards"] += 1; tot["pieces"] += sum(1 for v in lab if v > 0)
                    tot["queens"] += sum(1 for v in lab if v in (5, 11)); tot["kings"] += sum(1 for v in lab if v in (6, 12)); tot["bishops"] += sum(1 for v in lab if v in (3, 9))
        out["totals"] = tot
        return out

    def stats(self):
        c = {}
        for a in self.answers.values():
            k = a["answer"] if isinstance(a["answer"], str) else "piece"
            c[k] = c.get(k, 0) + 1
        return {"total": len(self.items), "answered": len(self.answers), "by_type": c}

    def image(self, it):
        p = Path(it["image"])
        p = p if p.is_absolute() else ROOT / p
        if p not in self.cache:
            if len(self.cache) > 8:
                self.cache.pop(next(iter(self.cache)))
            self.cache[p] = cv2.imread(str(p))
        return self.cache[p]


def board_to_img(corners):
    # board coords: file x, rank y (a1 corner = (0,0), h1 = (8,0), h8 = (8,8), a8 = (0,8))
    src = np.float32([[0, 0], [8, 0], [8, 8], [0, 8]])
    return cv2.getPerspectiveTransform(src, np.float32(corners))


def project(H, x, y):
    v = H @ np.array([x, y, 1.0])
    return int(round(v[0] / v[2])), int(round(v[1] / v[2]))


def render_crop(st, it):
    """Natural-orientation (camera) crop around the questioned square, cut straight from the stored frame pixels (no perspective warp): half a square of context left and right,
    1.8 squares above (tall pieces lean up in the image), half a square below; upscaled with Lanczos; the square itself outlined thinly."""
    img = st.image(it)
    h_, w_ = img.shape[:2]
    H = board_to_img(it["corners"])
    f, r = it["sq"] % 8, it["sq"] // 8
    poly = np.array([project(H, f, r), project(H, f + 1, r), project(H, f + 1, r + 1), project(H, f, r + 1)], float)
    x0, y0 = poly.min(0); x1, y1 = poly.max(0)
    sw, sh = x1 - x0, y1 - y0
    cx = (x0 + x1) / 2
    X0, X1 = cx - 1.1 * sw - 8, cx + 1.1 * sw + 8
    Y0, Y1 = y0 - 1.8 * sh - 8, y1 + 0.5 * sh + 8
    # keep a fixed aspect (4:5 w:h) so the layout does not jump
    wd, ht = X1 - X0, Y1 - Y0
    if wd / ht < 0.8:
        c = (X0 + X1) / 2; wd = 0.8 * ht; X0, X1 = c - wd / 2, c + wd / 2
    else:
        c = (Y0 + Y1) / 2; ht = wd / 0.8; Y0, Y1 = c - ht / 2, c + ht / 2
    scale = 640.0 / ht
    M = np.array([[scale, 0, -X0 * scale], [0, scale, -Y0 * scale]], np.float32)
    out = cv2.warpAffine(img, M, (int(round(wd * scale)), 640), flags=cv2.INTER_LANCZOS4, borderMode=cv2.BORDER_CONSTANT, borderValue=(255, 255, 255))
    q = ((poly - [X0, Y0]) * scale).astype(np.int32)
    cv2.polylines(out, [q], True, (0, 200, 255), 2, cv2.LINE_AA)
    return out


def render_frame(st, it):
    img = st.image(it).copy()
    H = board_to_img(it["corners"])
    h, w = img.shape[:2]
    s = FRAME_MAX / max(h, w)
    if s < 1:
        img = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
    else:
        s = 1.0
    P = lambda x, y: tuple(int(round(c * s)) for c in project(H, x, y))
    for i in range(9):
        cv2.line(img, P(i, 0), P(i, 8), (0, 255, 0), 1, cv2.LINE_AA)
        cv2.line(img, P(0, i), P(8, i), (0, 255, 0), 1, cv2.LINE_AA)
    f, r = it["sq"] % 8, it["sq"] // 8
    poly = np.array([P(f, r), P(f + 1, r), P(f + 1, r + 1), P(f, r + 1)])
    ov = img.copy()
    cv2.fillPoly(ov, [poly], (0, 255, 255))
    img = cv2.addWeighted(ov, 0.35, img, 0.65, 0)
    cv2.polylines(img, [poly], True, (0, 255, 255), 2, cv2.LINE_AA)
    cv2.circle(img, P(0, 0), 9, (0, 0, 255), -1)
    for i in range(8):
        cv2.putText(img, "abcdefgh"[i], P(i + .35, -.45), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 0), 2)
        cv2.putText(img, str(i + 1), P(-.45, i + .65), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 0), 2)
    for k, c in enumerate(it.get("labels") or []):
        if c:
            x, y = P(k % 8 + .3, k // 8 + .7)
            col = (255, 255, 255) if c <= 6 else (60, 60, 255)
            cv2.putText(img, LETTERS[c], (x, y), cv2.FONT_HERSHEY_SIMPLEX, .8, (0, 0, 0), 4)
            cv2.putText(img, LETTERS[c], (x, y), cv2.FONT_HERSHEY_SIMPLEX, .8, col, 2)
    return img


def dedup(g):
    seen, out = set(), []
    for c, p, *rest in g or []:
        if c not in seen:
            seen.add(c); out.append([c, p] + rest)
    return out[:3]


def jpg(a):
    return cv2.imencode(".jpg", a, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()


class Handler(BaseHTTPRequestHandler):
    st = None

    def log_message(self, *a):
        pass

    def send(self, body, ctype, code=200):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "max-age=300" if "image" in ctype else "no-store")
        self.end_headers()
        self.wfile.write(body)

    def sendj(self, obj, code=200):
        self.send(json.dumps(obj).encode(), "application/json", code)

    def do_GET(self):
        u = urlparse(self.path)
        st = self.st
        try:
            if u.path == "/":
                self.send((HERE / "index.html").read_bytes(), "text/html; charset=utf-8")
            elif u.path == "/stats":
                self.sendj(st.stats())
            elif u.path == "/api/summary":
                self.sendj(st.summary())
            elif u.path == "/api/queue":
                self.sendj([dict(it, labels=None, corners=None, guesses=dedup(it.get("guesses")), ans=st.answers.get(it["qid"]), v=st.v)
                            for it in st.items])
            else:
                m = re.fullmatch(r"/(crop|frame)/(.+)\.jpg", u.path)
                it = m and st.by_qid.get(m.group(2))
                if not it:
                    return self.send(b"not found", "text/plain", 404)
                if parse_qs(u.query).get("v", [""])[0] != st.v:  # a page from before a restart/switch has old JS: never show it a plausible square
                    return self.send(b"stale page: reload", "text/plain", 409)
                fn = render_crop if m.group(1) == "crop" else render_frame
                self.send(jpg(fn(st, it)), "image/jpeg")
        except Exception as e:
            self.send(repr(e).encode(), "text/plain", 500)

    def do_POST(self):
        if self.path != "/api/answer":
            return self.send(b"not found", "text/plain", 404)
        try:
            d = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            if d.get("v") != self.st.v:
                return self.send(b"stale page: reload (answer belongs to another queue)", "text/plain", 409)
            self.st.answer(d["qid"], d.get("answer"), d.get("mode"))
            self.sendj(self.st.stats())
        except Exception as e:
            self.send(repr(e).encode(), "text/plain", 400)


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    q = args[0] if args else ROOT / "data/harvest/queue/queue.jsonl"
    a = args[1] if len(args) > 1 else Path(q).parent / "answers.jsonl"
    Handler.st = State(q, a)
    print(f"{len(Handler.st.items)} items, {len(Handler.st.answers)} answered; http://localhost:8765", flush=True)
    ThreadingHTTPServer(("127.0.0.1", 8765), Handler).serve_forever()


if __name__ == "__main__":
    main()
