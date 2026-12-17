#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")/.."
choice=${1:-RPP}
case "$choice" in
  RPP|DWB) ;;
  *) echo 'Use RPP or DWB'; exit 2 ;;
esac
name="$(date +%Y%m%d-%H%M%S)-$choice"
LAB_DOMAIN=${LAB_DOMAIN:-87} bash patrol_run.sh "patrol/$name" maps/maze-slam.yaml navfn "$choice"
python3 - "$name" <<'PY'
import sys
from pathlib import Path
sys.path.insert(0,'patrol')
from analyze import analyze
s=analyze(Path('patrol')/sys.argv[1])
assert s['summary']['passed']==7
PY
