#!/bin/sh
# Blender 4.2.9 LTS (official Linux build) for the synthetic-data renderer; checked against the published SHA-256.
set -e
mkdir -p "$HOME/chess180/tools" && cd "$HOME/chess180/tools"
B=https://download.blender.org/release/Blender4.2
curl -sSL --retry 3 -o blender-4.2.9-linux-x64.tar.xz "$B/blender-4.2.9-linux-x64.tar.xz"
curl -sSL --retry 3 -o blender-4.2.9.sha256 "$B/blender-4.2.9.sha256"
want=$(grep "linux-x64.tar.xz" blender-4.2.9.sha256 | cut -d" " -f1)
have=$(sha256sum blender-4.2.9-linux-x64.tar.xz | cut -d" " -f1)
echo "want $want"; echo "have $have"
[ "$want" = "$have" ] || { echo CHECKSUM_MISMATCH; exit 1; }
nice -n 10 tar -xJf blender-4.2.9-linux-x64.tar.xz
ls blender-4.2.9-linux-x64 | head -20
ldd blender-4.2.9-linux-x64/blender | grep "not found" || echo "all shared libraries found"
echo BLENDER_READY
