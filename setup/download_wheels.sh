#!/usr/bin/env bash
# Run on the Mac. Downloads Linux-aarch64 / Python 3.10 wheels for Claude's offline sandbox.
# Writes to setup/wheels/. If a package fails, it's skipped; tell Claude which ones.
set -u
cd "$(dirname "$0")"
mkdir -p wheels
PLAT="--platform manylinux2014_aarch64 --platform manylinux_2_17_aarch64 --platform manylinux_2_28_aarch64 --python-version 3.10 --implementation cp --only-binary=:all:"
PIP="python3 -m pip download -d wheels $PLAT"

# CPU torch for aarch64 lives on the regular PyPI index.
$PIP torch torchvision || echo "FAILED: torch"
$PIP mujoco || echo "FAILED: mujoco"
$PIP scipy pandas matplotlib tqdm pyarrow huggingface_hub chess || echo "FAILED: misc"
# lerobot pulls lots of deps; try it, but loaders can fall back to pyarrow + av if it fails.
$PIP lerobot || echo "FAILED: lerobot (ok, will use pyarrow fallback)"
$PIP av || echo "FAILED: av (video decoding)"
du -sh wheels; ls wheels | wc -l
