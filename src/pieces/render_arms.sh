#!/bin/bash
# Render the new 4,800 frames of each experiment arm (same ids/seeds; only --piece_source differs).
# usage: src/pieces/render_arms.sh A0 A1 A2   (run from the repo root)
BL=data/pieces/dl/blender-4.2.3-linux-x64/blender
LIBS="--meshlib staunton=data/pieces/meshes/lib_staunton --meshlib tripo=data/pieces/meshes/lib_tripo"
for ARM in "$@"; do
  case $ARM in A0) SRC=procedural;; A1) SRC=staunton;; A2) SRC=tripo;; A3) SRC=both;; esac
  for p in 0 1 2 3; do
    $BL -b -P src/pieces/blender_render.py -- --fens data/pieces/fens.txt --out data/pieces/synth_$ARM/part$p --assets data/pieces/assets \
        --start $((40000 + p*1200)) --n 1200 --seed 7 --samples 16 --piece_source $SRC $LIBS > data/pieces/render_${ARM}_$p.log 2>&1 &
  done
  wait
  echo "$ARM done $(date)" >> data/pieces/render_arms.done
done
