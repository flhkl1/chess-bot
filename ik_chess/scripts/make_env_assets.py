"""Fetch the CC0 scenery assets (Poly Haven, https://polyhaven.com/license) and bake them into ik_chess/assets/env/.
Textures: 2K diffuse JPGs (light oak table, ash veneer = light squares, lacquered cherry = dark squares and frame).
Sky: photo_studio_01 HDRI (1K .hdr) tone-mapped, warmed, lower hemisphere faded to the fog colour, baked to six 1024 px cube faces
in MuJoCo's skybox convention (right=+x, left=-x, back=+y, front=-y, faces mirrored).
  python ik_chess/scripts/make_env_assets.py"""
import json, os, urllib.request
from pathlib import Path
import cv2, numpy as np

OUT = Path(__file__).resolve().parents[1] / "ik_chess" / "assets" / "env"
H = {"User-Agent": "cs180-sim-scenery/1.0"}
TEX = {"oak_veneer_01": "table_oak.jpg", "ash_veneer": "square_light.jpg", "lacquered_cherry_wood": "square_dark.jpg"}
HDRI = "photo_studio_01"
CREAM = np.array([0.93, 0.89, 0.80])        # fog / horizon colour (linear-ish, display space)
FACE = 1024


def get(url):
    return urllib.request.urlopen(urllib.request.Request(url, headers=H)).read()


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    for pid, fn in TEX.items():
        if not (OUT / fn).exists():
            d = json.loads(get(f"https://api.polyhaven.com/files/{pid}"))
            raw = get(d["Diffuse"]["2k"]["jpg"]["url"])
            (OUT / fn).write_bytes(raw)
    d = json.loads(get(f"https://api.polyhaven.com/files/{HDRI}"))
    buf = np.frombuffer(get(d["hdri"]["1k"]["hdr"]["url"]), np.uint8)
    open(os.environ.get("TMPDIR", "/tmp") + "/_env.hdr", "wb").write(buf.tobytes())
    x = cv2.imread(os.environ.get("TMPDIR", "/tmp") + "/_env.hdr", cv2.IMREAD_UNCHANGED).astype(np.float32)[:, :, ::-1]
    os.remove(os.environ.get("TMPDIR", "/tmp") + "/_env.hdr")
    y = np.clip(x / (1 + x), 0, 1) ** (1 / 2.2) * 1.30
    y = np.clip(y * np.array([1.0, 0.965, 0.90]), 0, 1)          # warm daylight grade
    y = cv2.GaussianBlur(y, (0, 0), 3)                              # a backdrop: a little out of focus
    Hh, Ww = y.shape[:2]

    def sample(d):
        d = d / np.linalg.norm(d, axis=-1, keepdims=True)
        lon = np.arctan2(d[..., 1], d[..., 0])
        lat = np.arcsin(np.clip(d[..., 2], -1, 1))
        px = ((lon / (2 * np.pi) + 0.5) % 1.0) * (Ww - 1)
        py = (0.5 - lat / np.pi) * (Hh - 1)
        c = cv2.remap(y, px.astype(np.float32), py.astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_WRAP)
        w = np.clip((-lat) / 0.10, 0, 1)[..., None]                  # fade below the horizon to the fog colour
        w = w * w * (3 - 2 * w)
        return c * (1 - w) + CREAM * w

    u = np.linspace(-1, 1, FACE)
    U, V = np.meshgrid(u, u)
    z = np.array([0, 0, 1.0])
    faces = {}
    for name, f in (("right", (1, 0, 0)), ("left", (-1, 0, 0)), ("back", (0, 1, 0)), ("front", (0, -1, 0))):
        f = np.array(f, float)
        R = np.cross(f, z)
        d = f + U[..., None] * R + (-V)[..., None] * z
        faces[name] = sample(d)[:, ::-1]                            # MuJoCo shows cube faces mirrored
    faces["up"] = sample(z + U[..., None] * np.array([1.0, 0, 0]) + V[..., None] * np.array([0, 1.0, 0]))
    faces["down"] = np.tile(CREAM, (FACE, FACE, 1))
    for n, im in faces.items():
        cv2.imwrite(str(OUT / f"sky_{n}.png"), (np.clip(im, 0, 1)[:, :, ::-1] * 255).astype(np.uint8), [cv2.IMWRITE_PNG_COMPRESSION, 9])
    print("wrote", sorted(p.name for p in OUT.iterdir()), sum(p.stat().st_size for p in OUT.iterdir()) // 1024, "KB")


if __name__ == "__main__":
    main()
