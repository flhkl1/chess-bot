"""Long-lived model server: keeps the vision models loaded so the robot pays only the forward pass.

    dibs submit --cpus 4 --mem 8G --vram 3G --time 4h -- python ik_chess/real/piece_server.py --device cuda --port 8765

For a robot computer that cannot run the models (the Raspberry Pi on the rail carriage, issue #431), serve them from the laptop
on the robot's own network and point the robot's config at it ("vision_remote": "http://<laptop>:8765"):

    python ik_chess/real/piece_server.py --host 0.0.0.0 --yolo                  # YOLO + the DINOv2 recogniser
    python ik_chess/real/piece_server.py --host 0.0.0.0 --yolo --no-recogniser  # YOLO only (no recogniser checkpoint here)

POST /raw   body = npz(jpg JPEG bytes | img BGR uint8, corners (4,2), f)  ->  npz(type, lum, emb, elev)      (the DINOv2 recogniser)
POST /yolo  body = npz(jpg JPEG bytes | img BGR uint8, imgsz, conf)       ->  npz(xyxy (N,4), names (N,), conf (N,))   (YOLO, crop pixels)
GET /health -> "ok".

Binds to 127.0.0.1 unless --host says otherwise. Anything that can reach the port can send it images: open it only on the robot's
own network (the team's travel router), never on a venue's. A model the server was not started with answers 404, an error inside a
model answers 500, both with the reason as text (the client raises VisionUnavailable with it)."""
import argparse
import sys
import threading
import traceback
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real.recogniser import pack, unpack  # noqa: E402
from real.vision_remote import local_yolo_predict, request_image, yolo_answer  # noqa: E402


def make_handler(net, yolo=None):
    """`net`: the recogniser (raw(bgr, corners, f) -> dict) or None; `yolo`: an ultralytics YOLO (or anything local_yolo_predict
    accepts) or None. One lock per model: the HTTP server is threaded, the models are not meant to be called concurrently."""
    locks = {"net": threading.Lock(), "yolo": threading.Lock()}

    class H(BaseHTTPRequestHandler):
        def do_GET(self):
            self._reply(200, b"ok", "text/plain")

        def do_POST(self):
            try:
                req = unpack(self.rfile.read(int(self.headers["Content-Length"])))
            except Exception as e:  # noqa: BLE001
                return self._reply(400, f"bad request body: {type(e).__name__}: {e}".encode())
            route = self.path.rstrip("/") or "/raw"
            try:
                if route == "/raw":
                    if net is None:
                        return self._reply(404, b"the recogniser is not loaded (server started with --no-recogniser)")
                    f = float(req["f"]) or None
                    with locks["net"]:
                        out = net.raw(request_image(req), req["corners"], f)
                    return self._reply(200, pack(**{k: np_(v) for k, v in out.items()}))
                if route == "/yolo":
                    if yolo is None:
                        return self._reply(404, b"YOLO is not loaded (start the server with --yolo)")
                    with locks["yolo"]:
                        xyxy, names, confs = local_yolo_predict(yolo, request_image(req), int(req["imgsz"]), float(req["conf"]))
                    return self._reply(200, yolo_answer(xyxy, names, confs))
                return self._reply(404, f"no route {self.path}".encode())
            except Exception as e:  # noqa: BLE001 - report it to the client instead of dropping the connection
                traceback.print_exc()
                return self._reply(500, f"{route} failed: {type(e).__name__}: {e}".encode())

        def _reply(self, code, body: bytes, ctype="application/octet-stream"):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *a):
            pass
    return H


def np_(v):
    import numpy as np
    return np.asarray(v)


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--device", default="cpu", help="the recogniser's device: cpu, or cuda ONLY through dibs")
    ap.add_argument("--host", default="127.0.0.1", help="address to listen on; 0.0.0.0 = every network of this computer (robot network only)")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--ckpt", default=None)
    ap.add_argument("--threads", type=int, default=4)
    ap.add_argument("--yolo", action="store_true", help="also serve YOLO (weights/yolo11s-pieces-v1, ultralytics in .yolo_pkgs/)")
    ap.add_argument("--no-recogniser", action="store_true", help="do not load the DINOv2 recogniser (YOLO only)")
    return ap.parse_args(argv)


def main(argv=None):
    a = parse_args(argv)
    if a.no_recogniser and not a.yolo:
        sys.exit("nothing to serve: --no-recogniser without --yolo")
    net = None
    if not a.no_recogniser:
        from real.recogniser import LocalNet
        net = LocalNet(a.ckpt, device=a.device, threads=a.threads)
    yolo = None
    if a.yolo:
        from real.vision_remote import load_local_yolo
        yolo = load_local_yolo()
    served = ", ".join(n for n, m in (("recogniser /raw", net), ("YOLO /yolo", yolo)) if m is not None)
    print(f"serving {served} on {a.host}:{a.port} (recogniser device {a.device})", flush=True)
    if a.host not in ("127.0.0.1", "localhost", "::1"):
        print("WARNING: reachable from the network: anything that can reach this port can send it images. Robot network only.", flush=True)
    ThreadingHTTPServer((a.host, a.port), make_handler(net, yolo)).serve_forever()


if __name__ == "__main__":
    main()
