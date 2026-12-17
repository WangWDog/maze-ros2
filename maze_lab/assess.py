"""Map fidelity vs the original SDF, unregistered, sampled at 5 cm."""
from pathlib import Path
import sys,json,yaml
import numpy as np
from scipy import ndimage as nd
from PIL import Image
from geometry import clearance
def evaluate(path):
    cfg=yaml.safe_load(path.read_text())
    pic=np.flipud(np.asarray(Image.open(path.parent/cfg['image'])))
    ox,oy,_=cfg['origin'];r=cfg['resolution']
    a=np.arange(-9.975,10,.05)
    x,y=np.meshgrid(a,a)
    d=clearance(x,y)
    labels,_=nd.label(d>.22)
    reachable=labels==labels[200,200]
    img=nd.map_coordinates(pic,[(y-oy)/r-.5,(x-ox)/r-.5],order=0,cval=205)
    free=img>245;wall=img<50
    dist=nd.distance_transform_edt(~wall)*.05
    edge=(d<.04)&(d>0)
    # Include the exterior pixel row when checking border returns.
    rows,cols=np.where(pic<50)
    from scipy.spatial import cKDTree
    tree=cKDTree(np.c_[ox+(cols+.5)*r,oy+(rows+.5)*r])
    visible_edge=edge & nd.binary_dilation(reachable,iterations=7)
    residual=tree.query(np.c_[x[visible_edge],y[visible_edge]])[0]
    metrics=dict(boundary_p50_m=float(np.median(residual)),boundary_p95_m=float(np.percentile(residual,95)),
                 reachable_boundary_15cm_pct=100*float(np.mean(residual<=.15)),reachable_cells=int(reachable.sum()),reachable_free_pct=100*free[reachable].mean(),
                 unknown_pct=100*(img[reachable]==205).mean(),false_blocked_pct=100*wall[reachable].mean(),
                 wall_within_15cm_pct=100*(dist[edge]<=.15001).mean(),
                 occupied_farther_15cm_from_solid_pct=100*(d[wall]>.15).mean(),
                 map_resolution=r)
    islands,n=nd.label(reachable&~free)
    for k in np.argsort(np.bincount(islands.ravel())[1:])[::-1][:8]+1:
        m=islands==k
        print(round(m.sum()*.0025,2),round(x[m].mean(),2),round(y[m].mean(),2))
    print(metrics)
    path.with_suffix('.metrics.json').write_text(json.dumps(metrics,indent=2))
if __name__=='__main__':evaluate(Path(sys.argv[1]))
