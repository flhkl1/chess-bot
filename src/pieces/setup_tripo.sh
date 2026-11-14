#!/bin/bash
# Set up TripoSR in its own venv (does not touch the project venv). Run from the repo root.
set -e
export UV_LINK_MODE=hardlink UV_HTTP_TIMEOUT=300
mkdir -p data/pieces/tripo && cd data/pieces/tripo
[ -d repo ] || git clone --depth 1 https://github.com/VAST-AI-Research/TripoSR.git repo
[ -d venv ] || ~/.local/bin/uv venv --python 3.11 venv
~/.local/bin/uv pip install --python venv/bin/python torch torchvision --index-url https://download.pytorch.org/whl/cu124
~/.local/bin/uv pip install --python venv/bin/python omegaconf einops "transformers<4.50" trimesh "rembg[cpu]" huggingface-hub scikit-image pillow numpy
cp ../../../src/pieces/torchmcubes_shim.py repo/torchmcubes.py   # replaces torchmcubes (its CUDA build failed here)
# weights (stabilityai/TripoSR, ungated) download on first use. Photos: see subprojects/piece-recognition/photo_manifest.json
# (Commons page URLs; fetch the 800-1280 px thumbnail with the MediaWiki imageinfo API, iiurlwidth=1280, a generic User-Agent,
# and >=2.5 s between requests: Wikimedia rate-limits with HTTP 429). Then:
#   cd data/pieces/tripo && venv/bin/python ../../../src/pieces/tripo_batch.py ../../../subprojects/piece-recognition/photo_manifest.json ../meshes/tripo
