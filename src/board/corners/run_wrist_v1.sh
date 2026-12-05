#!/bin/bash
# Wrist-view renders for the board-corner model: 3 Blender processes, 1000 frames per chunk, 12 chunks. Restartable (DONE files);
# `touch ~/chess180/work/synth/wrist_v1/STOP` ends it after the chunks in progress.
cd ~/chess180
B=cb_branch
P=assets_ext/piece_models
OUT=work/synth/wrist_v1
mkdir -p $OUT logs
worker() {
  for part in $(seq $1 3 11); do
    [ -e $OUT/STOP ] && break
    d=$OUT/part$(printf %02d $part)
    [ -e $d/DONE ] && continue
    rm -rf $d
    LIBS=$(for l in $P/lib_*; do [ -f $l/index.json ] && echo --lib $l; done)
    tools/blender.sh -b -P $B/src/board/corners/render_wrist.py -- --web $B/src/pieces/yolo/canon/synth/render_web.py --fx 246.5 \
      --renderer $B/src/pieces/blender_render.py --fens work/synth/fens.txt --out $d --assets assets_ext/render_assets $LIBS \
      --start $((300000 + part * 1000)) --n 1000 --seed 21 --samples 16 --p_occ 0.2 > $d.log 2>&1 && touch $d/DONE
  done
}
echo "[wrist v1] start $(date)" >> logs/run_wrist_v1.log
for w in 0 1 2; do worker $w & done
wait
echo "[wrist v1] end $(date)" >> logs/run_wrist_v1.log
