"""Long-lived model server (localhost): keeps the ViT-S loaded so the runner pays only the forward pass.

    dibs submit --cpus 4 --mem 8G --vram 3G --time 4h -- python ik_chess/real/piece_server.py --device cuda --port 8765

POST /raw  body = npz(img BGR uint8, corners (4,2), f)  ->  npz(type, lum, emb, elev). GET /health -> "ok".
Binds to 127.0.0.1 only. Use `--device cpu` for a CPU server (no GPU, no dibs needed for a small CPU job)."""
import argparse
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from real.recogniser import LocalNet, pack, unpack  # noqa: E402


def make_handler(net):
    class H(BaseHTTPRequestHandler):
        def do_GET(self):
            self.send_response(200)
            self.end_headers()
            self.wfile.write(b"ok")

        def do_POST(self):
            req = unpack(self.rfile.read(int(self.headers["Content-Length"])))
            f = float(req["f"]) or None
            out = net.raw(req["img"], req["corners"], f)
            body = pack(**{k: np_(v) for k, v in out.items()})
            self.send_response(200)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, *a):
            pass
    return H


def np_(v):
    import numpy as np
    return np.asarray(v)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--device", default="cpu")
    ap.add_argument("--port", type=int, default=8765)
    ap.add_argument("--ckpt", default=None)
    ap.add_argument("--threads", type=int, default=4)
    a = ap.parse_args()
    net = LocalNet(a.ckpt, device=a.device, threads=a.threads)
    print(f"serving on 127.0.0.1:{a.port} ({a.device})", flush=True)
    ThreadingHTTPServer(("127.0.0.1", a.port), make_handler(net)).serve_forever()
