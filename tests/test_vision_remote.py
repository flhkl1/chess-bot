"""Vision models on another computer (#431): the robot computer (the Raspberry Pi on the carriage) sends images to piece_server.py on the
laptop. A real HTTP server on 127.0.0.1 (random port) with a FAKE recogniser and a FAKE YOLO: no torch, no ultralytics, no camera, no arm."""
import sys
import threading
import time
from http.server import ThreadingHTTPServer
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

cv2 = pytest.importorskip("cv2")
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ik_chess"))
from real import piece_server as S  # noqa: E402
from real import vision_remote as V  # noqa: E402
from real.recogniser import RemoteNet  # noqa: E402


# ---- fakes ------------------------------------------------------------------------------------------------------------------------------
class _T:
    """Stands in for a torch tensor: .cpu().numpy()."""
    def __init__(self, a):
        self.a = np.asarray(a)

    def cpu(self):
        return self

    def numpy(self):
        return self.a


class FakeYolo:
    """ultralytics-shaped results. Boxes depend only on the crop SIZE and conf (JPEG is lossy, sizes are not)."""
    names = {0: "P", 1: "q", 2: "K"}

    def __init__(self, fail=False):
        self.calls, self.fail = [], fail

    def predict(self, crop, imgsz, conf, agnostic_nms, verbose):
        self.calls.append(dict(shape=crop.shape, imgsz=imgsz, conf=conf, agnostic_nms=agnostic_nms))
        if self.fail:
            raise RuntimeError("CUDA out of memory (fake)")
        h, w = crop.shape[:2]
        boxes = [([1, 2, w / 2, h / 2], 0, 0.9), ([w / 4, h / 4, w - 1, h - 1], 1, 0.4), ([0, 0, 5, 5], 2, 0.1)]
        keep = [b for b in boxes if b[2] >= conf]
        r = SimpleNamespace(names=self.names, boxes=SimpleNamespace(
            xyxy=_T(np.array([b[0] for b in keep], np.float32).reshape(-1, 4)),
            cls=_T(np.array([b[1] for b in keep], np.float32)),
            conf=_T(np.array([b[2] for b in keep], np.float32))))
        return [r]


class FakeNet:
    """The recogniser's raw(): echoes what it was given so the test can see the frame arrived."""
    def __init__(self):
        self.calls = []

    def raw(self, bgr, corners, f):
        self.calls.append((bgr.shape, np.asarray(corners, float), f))
        return {"type": np.full((64, 13), float(bgr.mean()), np.float32), "lum": np.zeros(64, np.float32),
                "emb": np.zeros((64, 4), np.float32), "elev": np.float64(42.0)}


def frame(h=360, w=640, seed=0):
    """A smooth test image (JPEG keeps smooth images close; noise would not survive and would test nothing useful)."""
    y, x = np.mgrid[0:h, 0:w]
    img = np.stack([(x * 255 // w), (y * 255 // h), ((x + y) * 255 // (w + h))], -1).astype(np.uint8)
    return np.roll(img, seed, axis=1)


@pytest.fixture
def server():
    started = []

    def start(net=None, yolo=None):
        srv = ThreadingHTTPServer(("127.0.0.1", 0), S.make_handler(net, yolo))
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        started.append(srv)
        return f"http://127.0.0.1:{srv.server_address[1]}"
    yield start
    for s in started:
        s.shutdown()
        s.server_close()


def closed_port_url():
    import socket
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()                                  # nothing listens here now
    return f"http://127.0.0.1:{port}"


# ---- YOLO -------------------------------------------------------------------------------------------------------------------------------
def test_remote_yolo_returns_exactly_what_local_yolo_returns(server):
    yolo = FakeYolo()
    url = server(yolo=yolo)
    crop = frame(300, 500)
    local = V.local_yolo_predict(yolo, crop, 640, 0.15)
    remote = V.RemoteYolo(url).predict(crop, 640, 0.15)
    assert np.allclose(local[0], remote[0]) and local[1] == remote[1] and np.allclose(local[2], remote[2])
    assert remote[1] == ["P", "q"] and remote[0].shape == (2, 4) and remote[0].dtype == np.float32
    # the server got the crop at its size, with class-agnostic NMS and the asked-for size and threshold
    c = yolo.calls[-1]
    assert c["shape"] == (300, 500, 3) and c["imgsz"] == 640 and abs(c["conf"] - 0.15) < 1e-6 and c["agnostic_nms"] is True


def test_remote_yolo_no_boxes_keeps_the_shapes(server):
    url = server(yolo=FakeYolo())
    xyxy, names, confs = V.RemoteYolo(url).predict(frame(), 640, 0.95)
    assert xyxy.shape == (0, 4) and names == [] and confs.shape == (0,)


def test_detector_picks_remote_from_config_and_never_loads_ultralytics(server, monkeypatch):
    url = server(yolo=FakeYolo())
    monkeypatch.setattr(V, "load_local_yolo", lambda *a, **k: pytest.fail("loaded the local YOLO although vision_remote is set"))
    det = V.YoloDetector.from_config(SimpleNamespace(vision_remote=url))
    xyxy, names, _ = det.predict(frame(), 640, 0.15)
    assert names == ["P", "q"] and "ultralytics" not in sys.modules


def test_detector_runs_locally_without_vision_remote():
    yolo = FakeYolo()
    det = V.YoloDetector(None, model=yolo)
    assert det.remote is None and det.predict(frame(), 640, 0.5)[1] == ["P"]


def test_yolo_missing_on_the_server_is_a_clear_error(server):
    url = server(net=FakeNet())                # started without --yolo
    with pytest.raises(V.VisionUnavailable, match="404.*--yolo"):
        V.RemoteYolo(url).predict(frame(), 640, 0.15)


def test_error_inside_the_model_comes_back_as_text(server):
    url = server(yolo=FakeYolo(fail=True))
    with pytest.raises(V.VisionUnavailable, match="500.*CUDA out of memory"):
        V.RemoteYolo(url).predict(frame(), 640, 0.15)


# ---- recogniser -------------------------------------------------------------------------------------------------------------------------
@pytest.mark.parametrize("jpeg", [True, False])
def test_recogniser_round_trip_jpeg_and_raw(server, jpeg):
    net = FakeNet()
    url = server(net=net)
    img = frame()
    corners = [[10, 10], [600, 12], [590, 340], [12, 330]]
    out = RemoteNet(url, jpeg=jpeg).raw(img, corners, 1100.0)
    shape, got_corners, f = net.calls[-1]
    assert shape == img.shape and np.allclose(got_corners, corners) and f == 1100.0
    assert out["type"].shape == (64, 13) and float(out["elev"]) == 42.0
    assert abs(float(out["type"][0, 0]) - img.mean()) < (1.0 if jpeg else 1e-3)     # the frame arrived (JPEG: within a grey level)


def test_jpeg_is_much_smaller_than_the_old_raw_transport():
    img = cv2.resize(frame(), (1280, 720))
    raw = len(V.pack(img=img))
    jpg = len(V.pack(jpg=V.encode_jpeg(img)))
    assert jpg < raw / 3


def test_recogniser_missing_on_the_server_is_a_clear_error(server):
    url = server(yolo=FakeYolo())              # started with --no-recogniser
    with pytest.raises(V.VisionUnavailable, match="404.*no-recogniser"):
        RemoteNet(url).raw(frame(), [[0, 0], [1, 0], [1, 1], [0, 1]], None)


def test_recogniser_follows_vision_remote_in_the_config(monkeypatch):
    from real import recogniser as R
    monkeypatch.setattr(R, "LocalNet", lambda *a, **k: pytest.fail("built a local recogniser although vision_remote is set"))
    monkeypatch.setattr(R, "_paths", lambda: None)
    monkeypatch.setattr(R, "load_calibration", lambda *a, **k: {})
    rec = R.PieceRecogniser.from_config(SimpleNamespace(recogniser={}, vision_remote="http://laptop:8765"))
    assert isinstance(rec.net, RemoteNet) and rec.net.url == "http://laptop:8765"
    rec2 = R.PieceRecogniser.from_config(SimpleNamespace(recogniser={"remote": "http://other:1"}, vision_remote="http://laptop:8765"))
    assert rec2.net.url == "http://other:1"                     # an explicit recogniser.remote wins


# ---- link problems ----------------------------------------------------------------------------------------------------------------------
def test_unreachable_server_is_retried_then_reported():
    url = closed_port_url()
    waits = []
    with pytest.raises(V.VisionUnavailable, match="unreachable after 3 tries.*--host"):
        V.post(url, "/yolo", b"x", timeout=1.0, retries=2, wait_s=0.25, sleep=waits.append)
    assert waits == [0.25, 0.25]


def test_a_server_that_comes_back_during_the_retries_is_used(server, monkeypatch):
    yolo = FakeYolo()
    url = server(yolo=yolo)
    real_urlopen = V.urllib.request.urlopen
    fails = {"n": 1}

    def flaky(*a, **k):                        # the first try is dropped (Wi-Fi), the retry gets through
        if fails["n"]:
            fails["n"] -= 1
            raise V.urllib.error.URLError("connection reset (fake)")
        return real_urlopen(*a, **k)
    monkeypatch.setattr(V.urllib.request, "urlopen", flaky)
    xyxy, names, _ = V.RemoteYolo(url, retries=2).predict(frame(), 640, 0.15)
    assert names == ["P", "q"] and len(yolo.calls) == 1


def test_slow_server_times_out_instead_of_hanging(monkeypatch):
    import socket
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    s.listen(1)                                # accepts the connection, never answers
    url = f"http://127.0.0.1:{s.getsockname()[1]}"
    t0 = time.time()
    try:
        with pytest.raises(V.VisionUnavailable, match="unreachable"):
            V.post(url, "/yolo", b"x", timeout=0.5, retries=0)
    finally:
        s.close()
    assert time.time() - t0 < 5.0


def test_health(server):
    assert V.health(server(yolo=FakeYolo())) == (True, "")
    ok, why = V.health(closed_port_url(), timeout=1.0)
    assert not ok and why


# ---- server command line ----------------------------------------------------------------------------------------------------------------
def test_server_listens_only_on_this_computer_unless_told():
    a = S.parse_args([])
    assert a.host == "127.0.0.1" and not a.yolo and not a.no_recogniser
    b = S.parse_args(["--host", "0.0.0.0", "--yolo", "--no-recogniser"])
    assert b.host == "0.0.0.0" and b.yolo and b.no_recogniser


def test_server_refuses_to_serve_nothing():
    with pytest.raises(SystemExit, match="nothing to serve"):
        S.main(["--no-recogniser"])


def test_preflight_checks_the_vision_server_instead_of_local_weights(server, tmp_path):
    from real.preflight_checks import calibration_files
    url = server(yolo=FakeYolo())
    cfg = SimpleNamespace(board_model=str(tmp_path / "b.json"), extrinsics_overhead="x", hand_eye="x", joint_residual="x",
                          intrinsics_dir=str(tmp_path), setup={}, vision_remote=url)
    problems, lines = calibration_files(cfg)
    assert not any("YOLO weights" in s for s in lines) and any(s.strip().startswith("ok") and "vision server" in s for s in lines)
    cfg.vision_remote = closed_port_url()
    problems, lines = calibration_files(cfg)
    assert any("vision server" in p and "not reachable" in p for p in problems)
