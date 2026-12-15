#!/usr/bin/env python3
"""Piece-recognition data collection page: the rig's cameras live in a browser; Collect saves one frame of every connected camera each
second, Finish stops and packs the session into a zip to download.

  python src/pieces/capture/capture_server.py                    # then open http://127.0.0.1:8010
  python src/pieces/capture/capture_server.py --interval 0.5 --cam overhead=/dev/v4l/by-id/... --cam side=...

The SERVER opens the cameras, as MJPG: three uncompressed streams do not fit on this PC's shared USB 2.0 bus (docs/LOG.md, 2026-11-21:
the third camera stayed black). The browser only shows the server's frames and never opens a camera itself. A camera that is not
plugged in shows "not connected" and is picked up when it appears. While this runs it HOLDS the cameras: stop it (Ctrl-C) before the
IK player or record_long.py needs them.

Output: data/piece_capture/<session>/<camera>/<NNNNN>.jpg (full resolution, JPEG q95), frames.csv (one row per saved frame: tick, time,
camera, file, label) and session.json (cameras, settings, counts); Finish writes data/piece_capture/<session>.zip. The optional label is
stored with every frame saved while it is set (e.g. the position as a FEN, the repo's fens.txt convention: `<placement> <white side>`).
"""
from __future__ import annotations

import argparse
import csv
import json
import os
import threading
import time
import zipfile
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2

ROOT = Path(__file__).resolve().parents[3]
BY_ID = "/dev/v4l/by-id/"
CAMERAS = {                  # the rig's three cameras (calib/ik_real.json): fixed by-id paths, the /dev/videoN numbers change on replug
    "overhead": BY_ID + "usb-046d_HD_Pro_Webcam_C920_438E8F5F-video-index0",
    "side": BY_ID + "usb-Sonix_Technology_Co.__Ltd._USB2.0_CAM1_USB2.0_CAM1-video-index0",
    "wrist": BY_ID + "usb-Global_Shutter_Camera_Global_Shutter_Camera_01.00.00-video-index0",
}
PREVIEW_W = 640              # live-view width (px); saved frames keep the full resolution
RETRY_S = 2.0                # a missing or failed camera is retried this often
STALE_S = 1.0                # a frame older than this is not saved (the camera stalled)


class Camera:
    """One camera on its own thread: keeps the newest frame; reopens after an unplug."""

    def __init__(self, name, path, size, fps):
        self.name, self.path, self.size, self.fps = name, path, size, fps
        self.lock = threading.Lock()
        self.frame, self.t, self.n = None, 0.0, 0
        self.status, self.rate = "starting", 0.0
        self._prev = (None, b"")              # (frame number, preview JPEG): encoded once per frame, shared by every viewer
        self._stop = threading.Event()
        self.thread = threading.Thread(target=self._run, name=f"cam-{name}", daemon=True)

    def _open(self):
        if not os.path.exists(self.path):
            self.status = "not connected"
            return None
        cap = cv2.VideoCapture(self.path, cv2.CAP_V4L2)
        if not cap.isOpened():
            self.status = "busy or failed to open (another program holds it?)"
            return None
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))       # compressed: three cameras fit on one USB 2.0 bus
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.size[0])
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.size[1])
        cap.set(cv2.CAP_PROP_FPS, self.fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        return cap

    def _run(self):
        while not self._stop.is_set():
            cap = self._open()
            if cap is None:
                self._stop.wait(RETRY_S)
                continue
            fails, t_rate, n_rate = 0, time.time(), 0
            while not self._stop.is_set():
                ok, f = cap.read()
                if not ok or f is None:
                    fails += 1
                    if fails > 30:               # about a second of nothing: unplugged or starved of USB bandwidth
                        self.status = "no frames (unplugged, or not enough USB bandwidth)"
                        break
                    time.sleep(0.03)
                    continue
                fails = 0
                now = time.time()
                with self.lock:
                    self.frame, self.t, self.n = f, now, self.n + 1
                self.status = f"live {f.shape[1]}x{f.shape[0]}"
                n_rate += 1
                if now - t_rate >= 2.0:
                    self.rate, t_rate, n_rate = n_rate / (now - t_rate), now, 0
            cap.release()
            self.rate = 0.0
            self._stop.wait(RETRY_S)

    def latest(self):
        with self.lock:
            return self.frame, self.t, self.n

    def preview(self):
        """JPEG of the newest frame at PREVIEW_W, or None."""
        f, _, n = self.latest()
        if f is None:
            return None
        if self._prev[0] != n:
            h = int(round(f.shape[0] * PREVIEW_W / f.shape[1]))
            ok, buf = cv2.imencode(".jpg", cv2.resize(f, (PREVIEW_W, h), interpolation=cv2.INTER_AREA), [cv2.IMWRITE_JPEG_QUALITY, 70])
            self._prev = (n, buf.tobytes() if ok else b"")
        return self._prev[1]

    def info(self):
        f, t, _ = self.latest()
        live = f is not None and time.time() - t < STALE_S
        return dict(name=self.name, path=self.path, status=self.status if live or not self.status.startswith("live") else "stalled",
                    live=live, fps=round(self.rate, 1), size=None if f is None else [f.shape[1], f.shape[0]])

    def stop(self):
        self._stop.set()


class Collector:
    """Collect = a new session folder; every `interval` s one frame per live camera; Finish = stop, then zip in the background."""

    def __init__(self, cams, out_dir, interval):
        self.cams, self.out_dir, self.interval = cams, Path(out_dir), interval
        self.lock = threading.Lock()
        self.session, self.dir, self.label = None, None, ""
        self.collecting, self.tick, self.saved, self.t0 = False, 0, {}, 0.0
        self.zip_state, self.zip_name, self.zip_error = "idle", None, None
        self._stop = threading.Event()
        self._thread = None

    def start(self, label=""):
        with self.lock:
            if self.collecting:
                return False, "already collecting"
            if self.zip_state == "packing":
                return False, "still packing the last session"
            self.session = time.strftime("%Y%m%d_%H%M%S")
            k = 1
            while (self.out_dir / self.session).exists():          # two sessions in the same second
                k += 1
                self.session = time.strftime("%Y%m%d_%H%M%S") + f"_{k}"
            self.dir = self.out_dir / self.session
            self.dir.mkdir(parents=True)
            self.label, self.tick, self.saved, self.t0 = label.strip(), 0, {c.name: 0 for c in self.cams}, time.time()
            self.zip_state, self.zip_name, self.zip_error = "idle", None, None
            with open(self.dir / "frames.csv", "w", newline="") as fh:
                csv.writer(fh).writerow(["tick", "unix_time", "camera", "file", "label"])
            self._write_meta()
            self.collecting = True
            self._stop.clear()
            self._thread = threading.Thread(target=self._run, name="collector", daemon=True)
            self._thread.start()
            return True, self.session

    def set_label(self, label):
        with self.lock:
            self.label = label.strip()

    def _run(self):
        nxt = time.time()
        while not self._stop.is_set():
            self._grab_once()
            nxt += self.interval
            self._stop.wait(max(0.0, nxt - time.time()))

    def _grab_once(self):
        with self.lock:
            tick, label, d = self.tick, self.label, self.dir
            self.tick += 1
        rows = []
        for c in self.cams:
            f, t, _ = c.latest()
            if f is None or time.time() - t > STALE_S:
                continue
            rel = f"{c.name}/{tick:05d}.jpg"
            (d / c.name).mkdir(exist_ok=True)
            cv2.imwrite(str(d / rel), f, [cv2.IMWRITE_JPEG_QUALITY, 95])
            rows.append([tick, f"{t:.3f}", c.name, rel, label])
        with self.lock:
            for r in rows:
                self.saved[r[2]] = self.saved.get(r[2], 0) + 1
            with open(d / "frames.csv", "a", newline="") as fh:
                csv.writer(fh).writerows(rows)

    def finish(self, wait=False):
        """Stop collecting and pack the zip: in the background for the page, in this thread with wait=True (Ctrl-C)."""
        with self.lock:
            if not self.collecting:
                return False, "not collecting"
            self.collecting = False
        self._stop.set()
        self._thread.join(timeout=5.0)
        with self.lock:
            self._write_meta()
            self.zip_state, self.zip_name = "packing", f"{self.session}.zip"
        if wait:
            self._pack()
        else:
            threading.Thread(target=self._pack, name="zip", daemon=True).start()
        return True, self.zip_name

    def _pack(self):
        try:
            tmp = self.out_dir / (self.zip_name + ".part")
            with zipfile.ZipFile(tmp, "w", zipfile.ZIP_STORED) as z:          # JPEGs do not compress: storing is fast
                for p in sorted(self.dir.rglob("*")):
                    if p.is_file():
                        z.write(p, Path(self.session) / p.relative_to(self.dir))
            tmp.replace(self.out_dir / self.zip_name)
            with self.lock:
                self.zip_state = "ready"
        except Exception as e:                  # noqa: BLE001  (shown on the page)
            with self.lock:
                self.zip_state, self.zip_error = "error", f"{type(e).__name__}: {e}"

    def _write_meta(self):
        meta = dict(session=self.session, started=time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(self.t0)), interval_s=self.interval,
                    cameras=[c.info() for c in self.cams], frames_saved=self.saved, ticks=self.tick, jpeg_quality=95,
                    note="one frame per live camera per tick; frames.csv has the label that was set when each frame was saved")
        (self.dir / "session.json").write_text(json.dumps(meta, indent=1))

    def status(self):
        with self.lock:
            return dict(collecting=self.collecting, session=self.session, label=self.label, ticks=self.tick, saved=dict(self.saved),
                        elapsed_s=round(time.time() - self.t0, 1) if self.collecting else None, interval_s=self.interval,
                        zip=dict(state=self.zip_state, name=self.zip_name, error=self.zip_error), out_dir=str(self.out_dir))


PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Piece Capture</title>
<style>
:root { --bg:#f6f7f9; --fg:#1d2330; --muted:#667085; --card:#fff; --line:#d9dde5; --ok:#1a7f4b; --warn:#b54708; --bad:#b42318; --accent:#2f5bd3; }
@media (prefers-color-scheme: dark) { :root { --bg:#12151b; --fg:#e7eaf0; --muted:#98a2b3; --card:#1b2029; --line:#2c3340; --ok:#3fb27f; --warn:#f0a35e; --bad:#f97066; --accent:#7a9cff; } }
* { box-sizing: border-box; }
body { margin:0; background:var(--bg); color:var(--fg); font:15px/1.4 system-ui, sans-serif; }
header { display:flex; flex-wrap:wrap; gap:12px; align-items:center; padding:12px 16px; border-bottom:1px solid var(--line); background:var(--card); position:sticky; top:0; z-index:1; }
h1 { font-size:17px; margin:0 12px 0 0; }
input[type=text] { flex:1 1 280px; min-width:0; padding:8px 10px; border:1px solid var(--line); border-radius:8px; background:var(--bg); color:var(--fg); font:inherit; }
button { padding:9px 18px; border-radius:8px; border:0; font:600 15px system-ui, sans-serif; cursor:pointer; color:#fff; }
button:disabled { opacity:.4; cursor:default; }
#collect { background:var(--ok); } #finish { background:var(--bad); }
#state { color:var(--muted); font-variant-numeric:tabular-nums; }
main { display:grid; grid-template-columns:repeat(auto-fit, minmax(min(320px, 100%), 1fr)); gap:12px; padding:12px 16px; }
.cam { background:var(--card); border:2px solid var(--line); border-radius:10px; overflow:hidden; transition:border-color .15s; }
.cam.flash { border-color:var(--ok); }
.cam .view { position:relative; aspect-ratio:16/9; background:#000; }
.cam img { display:block; width:100%; height:100%; object-fit:contain; }
.cam.off img { visibility:hidden; }
.cam .off-msg { display:none; position:absolute; inset:0; place-items:center; color:#98a2b3; font-size:14px; }
.cam.off .off-msg { display:grid; }
.cam .bar { display:flex; flex-wrap:wrap; justify-content:space-between; gap:2px 8px; padding:6px 10px; font-size:13px; }
.cam .name { font-weight:600; } .cam .st { color:var(--muted); } .cam .st.live { color:var(--ok); } .cam .st.down { color:var(--warn); }
#zip { padding:0 16px 16px; } #zip a { color:var(--accent); font-weight:600; }
</style></head>
<body>
<header>
  <h1>Piece capture</h1>
  <input id="label" type="text" placeholder="Label for the frames (optional): e.g. the position as a FEN, or a note">
  <button id="collect">Collect</button>
  <button id="finish" disabled>Finish</button>
  <span id="state">idle</span>
</header>
<main id="cams"></main>
<div id="zip"></div>
<script>
const $ = s => document.querySelector(s);
let cams = [], lastTick = -1;
async function api(path, body) {
  const r = await fetch(path, body === undefined ? {} : {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)});
  return r.json();
}
function tile(c) {
  const el = document.createElement('div');
  el.className = 'cam'; el.id = 'cam-' + c.name;
  el.innerHTML = `<div class="view"><img alt=""><div class="off-msg">no picture</div></div><div class="bar"><span class="name">${c.name}</span><span class="st"></span></div>`;
  $('#cams').appendChild(el);
  const img = el.querySelector('img');
  const next = () => setTimeout(() => { img.src = `/frame/${c.name}.jpg?t=${Date.now()}`; }, 150);
  img.onload = () => { el.classList.remove('off'); next(); };
  img.onerror = () => { el.classList.add('off'); setTimeout(next, 1000); };
  next();
}
function render(s) {
  for (const c of s.cameras) {
    const st = document.querySelector(`#cam-${c.name} .st`);
    if (!st) continue;
    st.textContent = c.live ? `${c.size[0]}x${c.size[1]}, ${c.fps} fps` + (s.collector.saved[c.name] !== undefined ? `, saved ${s.collector.saved[c.name]}` : '') : c.status;
    st.className = 'st ' + (c.live ? 'live' : 'down');
  }
  const k = s.collector;
  $('#collect').disabled = k.collecting || k.zip.state === 'packing';
  $('#finish').disabled = !k.collecting;
  $('#state').textContent = k.collecting ? `collecting ${k.session}: ${k.ticks} ticks in ${k.elapsed_s} s (one frame per live camera every ${k.interval_s} s)` :
                            k.zip.state === 'packing' ? `packing ${k.zip.name} ...` : 'idle';
  if (k.collecting && k.ticks !== lastTick) {
    lastTick = k.ticks;
    document.querySelectorAll('.cam').forEach(el => { el.classList.add('flash'); setTimeout(() => el.classList.remove('flash'), 200); });
  }
  const z = $('#zip');
  if (k.zip.state === 'ready') z.innerHTML = `Ready: <a href="/download/${k.zip.name}" download>${k.zip.name}</a> (also in ${k.out_dir})`;
  else if (k.zip.state === 'error') z.textContent = 'Packing failed: ' + k.zip.error;
  else if (k.zip.state !== 'packing') z.textContent = '';
}
let zipWas = 'idle';
async function poll() {
  try {
    const s = await api('/status');
    if (!cams.length) { cams = s.cameras; cams.forEach(tile); }
    render(s);
    if (zipWas === 'packing' && s.collector.zip.state === 'ready') location.href = `/download/${s.collector.zip.name}`;
    zipWas = s.collector.zip.state;
  } catch (e) { $('#state').textContent = 'server not reachable'; }
  setTimeout(poll, 500);
}
$('#collect').onclick = async () => { const r = await api('/collect', {label: $('#label').value}); if (!r.ok) alert(r.message); };
$('#finish').onclick = async () => { const r = await api('/finish', {}); if (!r.ok) alert(r.message); };
let labelTimer;
$('#label').oninput = () => { clearTimeout(labelTimer); labelTimer = setTimeout(() => api('/label', {label: $('#label').value}), 300); };
poll();
</script>
</body></html>
"""


def make_handler(cams, collector):
    by_name = {c.name: c for c in cams}

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):     # quiet: the page polls twice a second
            pass

        def _send(self, code, body, ctype, extra=None):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj, code=HTTPStatus.OK):
            self._send(code, json.dumps(obj).encode(), "application/json")

        def do_GET(self):
            path = self.path.split("?", 1)[0]
            if path == "/":
                return self._send(HTTPStatus.OK, PAGE.encode(), "text/html; charset=utf-8")
            if path == "/status":
                return self._json(dict(cameras=[c.info() for c in cams], collector=collector.status()))
            if path.startswith("/frame/") and path.endswith(".jpg"):
                c = by_name.get(path[len("/frame/"):-len(".jpg")])
                jpg = c.preview() if c else None
                return self._send(HTTPStatus.OK, jpg, "image/jpeg") if jpg else self._send(HTTPStatus.SERVICE_UNAVAILABLE, b"", "image/jpeg")
            if path.startswith("/download/") and path.endswith(".zip"):
                name = Path(path).name                   # a bare file name: nothing outside the output folder can be served
                p = collector.out_dir / name
                if not p.is_file():
                    return self._send(HTTPStatus.NOT_FOUND, b"no such zip", "text/plain")
                self.send_response(HTTPStatus.OK)
                self.send_header("Content-Type", "application/zip")
                self.send_header("Content-Length", str(p.stat().st_size))
                self.send_header("Content-Disposition", f'attachment; filename="{name}"')
                self.end_headers()
                with open(p, "rb") as fh:
                    while chunk := fh.read(1 << 20):
                        self.wfile.write(chunk)
                return None
            return self._send(HTTPStatus.NOT_FOUND, b"not found", "text/plain")

        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
            except json.JSONDecodeError:
                body = {}
            path = self.path.split("?", 1)[0]
            if path == "/collect":
                ok, msg = collector.start(str(body.get("label", "")))
                return self._json(dict(ok=ok, message=msg))
            if path == "/label":
                collector.set_label(str(body.get("label", "")))
                return self._json(dict(ok=True))
            if path == "/finish":
                ok, msg = collector.finish()
                return self._json(dict(ok=ok, message=msg))
            return self._json(dict(ok=False, message="not found"), HTTPStatus.NOT_FOUND)

    return Handler


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--cam", action="append", default=[], metavar="NAME=PATH", help="replaces the default three cameras (repeat for each)")
    ap.add_argument("--interval", type=float, default=1.0, help="seconds between saved frames (default 1)")
    ap.add_argument("--size", default="1280x720", help="capture resolution of every camera (the calibrated intrinsics are 1280x720)")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--out", default=str(ROOT / "data" / "piece_capture"), help="sessions and zips go here (data/ is git-ignored)")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8010)
    a = ap.parse_args(argv)
    spec = dict(s.split("=", 1) for s in a.cam) if a.cam else CAMERAS
    w, h = (int(v) for v in a.size.lower().split("x"))
    cams = [Camera(n, p, (w, h), a.fps) for n, p in spec.items()]
    for c in cams:
        c.thread.start()
    Path(a.out).mkdir(parents=True, exist_ok=True)
    collector = Collector(cams, a.out, a.interval)
    srv = ThreadingHTTPServer((a.host, a.port), make_handler(cams, collector))
    srv.daemon_threads = True
    print(f"piece capture: http://{a.host}:{a.port}  (cameras: {', '.join(f'{c.name}={c.path}' for c in cams)}; output {a.out})", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if collector.collecting:
            print(f"packing {collector.session} before exit ...", flush=True)
            collector.finish(wait=True)
        for c in cams:
            c.stop()
        srv.server_close()


if __name__ == "__main__":
    main()
