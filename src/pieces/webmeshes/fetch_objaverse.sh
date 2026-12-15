#!/bin/bash
# downloads objaverse/urls.txt ("uid url" per line) into objaverse/glb/, skipping files already there
cd ~/chess180/assets_ext/piece_models/objaverse
xargs -P 5 -L 1 sh -c '[ -s glb/$0.glb ] || curl -sS -L --retry 3 --max-time 600 -o glb/$0.glb $1 || echo FAIL $0' < urls.txt
echo "files: $(ls glb | wc -l), $(du -sh glb | cut -f1)"
echo FETCH_DONE
