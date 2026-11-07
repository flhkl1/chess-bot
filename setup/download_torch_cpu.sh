#!/usr/bin/env bash
# Run on the Mac. PyPI's Linux-ARM torch wheel is the CUDA build and won't load in Claude's sandbox,
# so fetch the CPU-only build from PyTorch's own index.
set -u
cd "$(dirname "$0")"
mkdir -p wheels_cpu
python3 -m pip download -d wheels_cpu --no-deps \
  --platform manylinux_2_28_aarch64 --platform manylinux2014_aarch64 \
  --python-version 3.10 --implementation cp --only-binary=:all: \
  --index-url https://download.pytorch.org/whl/cpu torch torchvision
ls -la wheels_cpu
