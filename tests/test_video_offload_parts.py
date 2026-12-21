"""video_offload.py (2026-12-20): a video over GitHub's 2 GiB asset limit goes up in parts, each streamed from its byte range of
the file. The parts' bytes and sha256s must be exactly the file's (game1220b's wrist.mp4: 3.7 GB, two parts)."""
import hashlib
import importlib.util
from pathlib import Path

SPEC = importlib.util.spec_from_file_location("video_offload", Path(__file__).resolve().parents[1] / "scripts" / "long_arm" / "video_offload.py")
vo = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(vo)


def read_all(r):
    out = b"".join(iter(lambda: r.read(65536), b""))
    r.close()
    return out


def test_parts_rebuild_the_file_and_hash_like_it(tmp_path):
    data = bytes(range(256)) * 19531 + b"tail"      # 5,000,000 bytes
    p = tmp_path / "v.mp4"
    p.write_bytes(data)
    size, part = len(data), 2_000_000
    n = -(-size // part)
    got = b""
    for k in range(n):
        start, length = k * part, min(part, size - k * part)
        chunk = read_all(vo._Range(p, start, length))
        assert len(chunk) == length
        assert vo.sha256_range(p, start, length) == hashlib.sha256(chunk).hexdigest()
        got += chunk
    assert n == 3 and got == data


def test_range_read_stops_at_its_length(tmp_path):
    p = tmp_path / "v.mp4"
    p.write_bytes(b"0123456789")
    r = vo._Range(p, 3, 4)
    assert r.read(2) == b"34" and r.read(-1) == b"56" and r.read(5) == b""
    r.close()
