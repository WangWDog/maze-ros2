#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
python3 tests.py
python3 validate.py comparison 3
cmp fill01/maze.pgm restored05/reloaded.pgm
cmp fill01/maze.pgm ../maps/maze-slam.pgm
python3 - <<'PY'
import csv,hashlib
from pathlib import Path
root=Path('comparison')
status=list(csv.DictReader((root/'status.csv').open()))
assert len(status)==12 and all(r['exit_code']=='0' for r in status)
for r in status:
    d=root/r['trial']
    log=(d/'gz.log').read_text(errors='ignore')
    assert 'Loading yaml file: '+str(Path('../maps/maze-slam.yaml').resolve()) in log
    assert 'Reached the goal!' in log
    for line in (d/'inputs.sha256').read_text().splitlines():
        digest,p=line.split('  ',1)
        assert hashlib.sha256((Path('..')/p).read_bytes()).hexdigest()==digest,p
rows=list(csv.DictReader((root/'trials.csv').open()))
for key in ['sim_s','init_error_m','localization_rmse_m','final_error_m','clearance_m','cross_y_m','max_gap_s']:
    vals=[float(r[key]) for r in rows]
    print(key,min(vals),sum(vals)/len(vals),max(vals))
print('exit139',sum(r['gz_exit139']=='True' for r in rows))
PY
PYTHONPATH=/usr/lib/python3/dist-packages python3 plots.py fill01/maze.yaml survey02 comparison
python3 export_data.py
cat comparison/summary.csv
