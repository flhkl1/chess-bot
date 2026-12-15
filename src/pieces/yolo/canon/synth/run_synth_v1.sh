#!/bin/bash
# Synthetic renders for PiecePose v1: 3 Blender processes side by side, 1000 frames per chunk, 30 chunks.
# Safe to start again: finished chunks (DONE file) are skipped. `touch ~/chess180/work/synth/v1/STOP` ends it after the chunks in progress.
# Every chunk uses all finished mesh libraries present at its start (lib_*/index.json), so a library added later joins from the next chunk.
cd ~/chess180
P=assets_ext/piece_models
OUT=work/synth/v1
mkdir -p $OUT logs
worker() {
  for part in $(seq $1 3 29); do
    [ -e $OUT/STOP ] && break
    d=$OUT/part$(printf %02d $part)
    [ -e $d/DONE ] && continue
    rm -rf $d
    LIBS=$(for l in $P/lib_*; do [ -f $l/index.json ] && echo --lib $l; done)
    tools/blender.sh -b -P chess-bot/src/pieces/yolo/canon/synth/render_web.py -- --renderer chess-bot/src/pieces/blender_render.py --fens work/synth/fens.txt \
      --out $d --assets assets_ext/render_assets $LIBS --start $((part * 1000)) --n 1000 --seed 11 --samples 24 > $d.log 2>&1 && touch $d/DONE
  done
}
echo "[synth v1] start $(date)" >> logs/run_synth_v1.log
for w in 0 1 2; do worker $w & done
wait
echo "[synth v1] end $(date)" >> logs/run_synth_v1.log
echo SYNTH_V1_DONE >> logs/run_synth_v1.log
