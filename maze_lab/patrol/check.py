import csv,json,math,sys
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from geometry import clearance
def read(d):
    return np.genfromtxt(d/'trajectory.csv',names=True,dtype=None,delimiter=',',encoding='utf8')
def tracking(xy,path):
    from scipy.spatial import cKDTree
    return cKDTree(path).query(xy)[0]
def summary(d):
    t=read(d)
    for phase in dict.fromkeys(t['phase']):
        if not (d/(phase+'.csv')).exists():continue
        a=t[t['phase']==phase]
        xy=np.c_[a['x'],a['y']]
        path=np.loadtxt(d/(phase+'.csv'),delimiter=',',skiprows=1)
        err=tracking(xy,path)
        print(phase,*np.round([a['t'][-1],*xy[-1],np.hypot(a['x']-a['mx'],a['y']-a['my']).max(),np.sqrt(np.mean(err**2)),(clearance(*xy.T)-.189).min(),(abs(a['v'])<.02).mean()],3))
if __name__=='__main__':
    for name in sys.argv[1:]:
        print(name,'end_t x y peak_loc rmse clearance stop_ratio')
        summary(Path(name))
