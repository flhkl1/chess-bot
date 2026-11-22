#!/usr/bin/env bash
# Local CI while GitHub Actions is unavailable: tools/ci/local_fast_tier.sh <sha|ref> [--force]   (see local_fast_tier.py)
exec python3 "$(dirname "$(readlink -f "$0")")/local_fast_tier.py" "$@"
