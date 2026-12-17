from pathlib import Path
import hashlib,sys
import numpy as np
from metrics import metrics
root=Path(sys.argv[1])
hashes=set()
for p in sorted(root.glob('*/result.json')):
    d=p.parent
    r=metrics(d)
    z=np.load(d/'costmap.npz')
    h=hashlib.sha256(z['grid'].tobytes()+z['origin'].tobytes()+z['resolution'].tobytes()).hexdigest()
    hashes.add(h)
    print(d.name,r['passed'],round(r['final_error_m'],3),round(r['clearance_m'],3),h[:8])
    assert r['max_gap_s']<.3 and r['passed'] and r['samples']>200
    assert 'Loading yaml file:' in (d/'gz.log').read_text(errors='ignore')
assert len(hashes)==1,hashes
assert len(list(root.glob('*/result.json')))==int(sys.argv[2])*4
