"""Fetch the two real Staunton models (geometry only; textures skipped) and verify checksums.

  python src/pieces/fetch_staunton.py            # -> data/pieces/meshes/{polyhaven,khronos}/
Poly Haven chess_set (CC0, by Riley Queen): https://polyhaven.com/a/chess_set
Khronos glTF-Sample-Assets ABeautifulGame (CC BY 4.0, Moeen Sayed and Mujtaba Sayed / ASWF; glTF conversion Ed Mackey).
Then: blender -b -P src/pieces/extract_staunton.py -- --poly data/pieces/meshes/polyhaven/chess_set.gltf \\
        --khr data/pieces/meshes/khronos/ABeautifulGame.glb --out data/pieces/meshes/lib_staunton
"""

import hashlib
import os
import urllib.request

UA = {"User-Agent": "chess-piece-research/0.1 (course project)"}
FILES = [
    ("https://dl.polyhaven.org/file/ph-assets/Models/gltf/1k/chess_set/chess_set_1k.gltf", "data/pieces/meshes/polyhaven/chess_set.gltf", "md5", "ceac1016348f797f3db112e3e70a96a4"),
    ("https://dl.polyhaven.org/file/ph-assets/Models/gltf/8k/chess_set/chess_set.bin", "data/pieces/meshes/polyhaven/chess_set.bin", "md5", "815ae6d5becbcdd836b29b0d644bba95"),
    ("https://raw.githubusercontent.com/KhronosGroup/glTF-Sample-Assets/main/Models/ABeautifulGame/glTF-Binary/ABeautifulGame.glb",
     "data/pieces/meshes/khronos/ABeautifulGame.glb", "sha256", "bd7133b4b322aae97c589b8839dae8155ad2546acb35ae32a127e722a959d007"),
]
for url, path, algo, want in FILES:
    os.makedirs(os.path.dirname(path), exist_ok=True)
    data = urllib.request.urlopen(urllib.request.Request(url, headers=UA), timeout=180).read()
    got = hashlib.new(algo, data).hexdigest()
    if got != want:
        raise SystemExit(f"{path}: {algo} {got} != expected {want}")
    open(path, "wb").write(data)
    print("ok", path, algo, got)
