#!/bin/bash
cd ~/chess180/assets_ext/piece_models/objaverse_big
xargs -P 4 -L 1 sh -c '[ -s glb/$0.glb ] || curl -sS -L --retry 3 --max-time 900 -o glb/$0.glb $1 || echo FAIL $0' < urls.txt
echo "files: $(ls glb | wc -l), $(du -sh glb | cut -f1)"
echo BIG_DONE
