"""The vision models on ANOTHER computer (issue #431): the robot computer (the Raspberry Pi 4 on the rail carriage) runs the game loop,
the planner and the servos, and sends camera images to `piece_server.py` on the laptop, which holds YOLO and the DINOv2 recogniser.

    laptop:  python ik_chess/real/piece_server.py --host 0.0.0.0 --yolo [--no-recogniser] [--device cuda via dibs]
    Pi:      "vision_remote": "http://<laptop address>:8765"   in the robot's config (calib/ik_real*.json)

Images go as JPEG (quality 95; the cameras already deliver MJPG), about 0.2-0.3 MB for a 1280x720 frame instead of about 2 MB of
zlib-compressed raw pixels. A server that cannot be reached is retried, then reported as VisionUnavailable with what to check; nothing
here touches the arm (a board read happens while the arm holds still).

Also the one place YOLO is loaded and called locally (`load_local_yolo`, `local_yolo_predict`), so the local and the remote path return
exactly the same thing: (xyxy (N, 4) float32 in crop pixels, class names [N], confidences (N,) float32)."""
from __future__ import annotations

import sys
import time
import urllib.error
import urllib.request
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
YOLO_PKGS = ROOT / ".yolo_pkgs"                     # ultralytics (AGPL) lives outside the shared venv
WEIGHTS = ROOT / "weights" / "yolo11s-pieces-v1" / "yolo11s_detect_pieces.pt"
JPEG_QUALITY = 95
DEFAULT_TIMEOUT_S = 20.0


class VisionUnavailable(RuntimeError):
    """The vision server could not be reached, does not hold the model asked for, or failed: the message says which."""


# ---- transport --------------------------------------------------------------------------------------------------------------------------
def pack(**arrs) -> bytes:
    from .recogniser import pack as _pack
    return _pack(**arrs)


def unpack(buf: bytes) -> dict:
    from .recogniser import unpack as _unpack
    return _unpack(buf)


def encode_jpeg(bgr, quality: int = JPEG_QUALITY) -> np.ndarray:
    """BGR uint8 image -> JPEG bytes as a uint8 array (so it travels inside the npz)."""
    import cv2
    ok, buf = cv2.imencode(".jpg", np.ascontiguousarray(bgr), [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise ValueError("JPEG encoding failed")
    return np.asarray(buf, np.uint8).reshape(-1)


def decode_jpeg(buf) -> np.ndarray:
    import cv2
    img = cv2.imdecode(np.asarray(buf, np.uint8).reshape(-1), cv2.IMREAD_COLOR)
    if img is None:
        raise ValueError("JPEG decoding failed")
    return img


def request_image(req: dict) -> np.ndarray:
    """Server side: the BGR image of a request, sent as JPEG (`jpg`) or as raw pixels (`img`, older clients)."""
    if "jpg" in req:
        return decode_jpeg(req["jpg"])
    if "img" in req:
        return np.asarray(req["img"], np.uint8)
    raise ValueError("request has no image (neither 'jpg' nor 'img')")


def post(url: str, path: str, body: bytes, timeout: float = DEFAULT_TIMEOUT_S, retries: int = 2, wait_s: float = 0.5,
         sleep=time.sleep) -> bytes:
    """POST `body` to url + path. A refused, dropped or timed-out connection is retried `retries` times; an HTTP error answer is not
    (the server is there and said no). Raises VisionUnavailable with the reason."""
    full = url.rstrip("/") + path
    last = None
    for attempt in range(retries + 1):
        try:
            with urllib.request.urlopen(urllib.request.Request(full, data=body), timeout=timeout) as r:
                return r.read()
        except urllib.error.HTTPError as e:              # the server answered: a missing model or an error inside it
            detail = e.read().decode("utf-8", "replace").strip()
            raise VisionUnavailable(f"vision server {full} answered {e.code}: {detail}") from e
        except (urllib.error.URLError, TimeoutError, ConnectionError, OSError) as e:
            last = e
            if attempt < retries:
                sleep(wait_s)
    raise VisionUnavailable(f"vision server {full} unreachable after {retries + 1} tries ({type(last).__name__}: {last}). "
                            "Check that piece_server.py runs on the laptop with --host, that both computers are on the same "
                            "network, and the address in vision_remote.") from last


def health(url: str, timeout: float = 3.0) -> tuple[bool, str]:
    """(True, "") if the vision server answers GET /health with "ok", else (False, the reason). One try, read-only."""
    try:
        with urllib.request.urlopen(url.rstrip("/") + "/health", timeout=timeout) as r:
            body = r.read().decode("utf-8", "replace").strip()
        return (True, "") if body == "ok" else (False, f"unexpected answer {body[:60]!r}")
    except Exception as e:  # noqa: BLE001
        return False, f"{type(e).__name__}: {e}"


# ---- YOLO -------------------------------------------------------------------------------------------------------------------------------
def load_local_yolo(weights=WEIGHTS):
    """Ultralytics' YOLO with the team's piece weights (laptop, or a robot computer that runs YOLO itself)."""
    if str(YOLO_PKGS) not in sys.path:
        sys.path.insert(0, str(YOLO_PKGS))
    from ultralytics import YOLO
    return YOLO(str(weights))


def local_yolo_predict(model, crop_bgr, imgsz: int = 640, conf: float = 0.15):
    """Class-agnostic NMS (YOLO is unsure of the type on these pieces; per-class NMS kept one box per guess). Crop pixels."""
    r = model.predict(crop_bgr, imgsz=int(imgsz), conf=float(conf), agnostic_nms=True, verbose=False)[0]
    xyxy = np.asarray(r.boxes.xyxy.cpu().numpy(), np.float32).reshape(-1, 4)
    names = [str(r.names[int(c)]) for c in r.boxes.cls.cpu().numpy()]
    confs = np.asarray(r.boxes.conf.cpu().numpy(), np.float32).reshape(-1)
    return xyxy, names, confs


class RemoteYolo:
    """YOLO on the vision server: the same answer as local_yolo_predict, the crop sent as JPEG."""

    def __init__(self, url: str, timeout: float = DEFAULT_TIMEOUT_S, retries: int = 2, quality: int = JPEG_QUALITY):
        self.url, self.timeout, self.retries, self.quality = url, timeout, retries, quality
        self.last_seconds = 0.0

    def predict(self, crop_bgr, imgsz: int = 640, conf: float = 0.15):
        t0 = time.time()
        body = pack(jpg=encode_jpeg(crop_bgr, self.quality), imgsz=np.int32(imgsz), conf=np.float32(conf))
        out = unpack(post(self.url, "/yolo", body, self.timeout, self.retries))
        self.last_seconds = time.time() - t0
        return (np.asarray(out["xyxy"], np.float32).reshape(-1, 4), [str(s) for s in out["names"]],
                np.asarray(out["conf"], np.float32).reshape(-1))


def yolo_answer(xyxy, names, confs) -> bytes:
    """Server side: pack a YOLO result (an empty result keeps its shapes)."""
    return pack(xyxy=np.asarray(xyxy, np.float32).reshape(-1, 4), names=np.array([str(n) for n in names], dtype=np.str_).reshape(-1),
                conf=np.asarray(confs, np.float32).reshape(-1))


class YoloDetector:
    """What PieceFinder calls: predict(crop_bgr, imgsz, conf) -> (xyxy, names, confs), here or on the vision server."""

    def __init__(self, remote_url: str | None = None, model=None):
        self.remote = RemoteYolo(remote_url) if remote_url else None
        self.model = None if self.remote else (model if model is not None else load_local_yolo())

    @classmethod
    def from_config(cls, cfg):
        return cls(getattr(cfg, "vision_remote", None) or None)

    def predict(self, crop_bgr, imgsz: int = 640, conf: float = 0.15):
        if self.remote is not None:
            return self.remote.predict(crop_bgr, imgsz, conf)
        return local_yolo_predict(self.model, crop_bgr, imgsz, conf)
