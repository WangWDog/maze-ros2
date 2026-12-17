"""Recompute all scores from trajectories, action results and archived plans."""
import csv,sys,json,math
from pathlib import Path
import numpy as np
from geometry import clearance

def distance_to_path(points,xy):
    a=xy[:-1]
    v=np.diff(xy,axis=0)
    d=points[:,None,:]-a[None,:,:]
    t=((d*v).sum(axis=2)/np.maximum((v*v).sum(axis=1),1e-15)).clip(0,1)
    return np.linalg.norm(d-t[:,:,None]*v,axis=2).min(axis=1)

def metrics(folder):
    res=json.loads((folder/'result.json').read_text())
    rows=np.genfromtxt(folder/'trajectory.csv',delimiter=',',names=True,dtype=None,encoding='utf-8')
    nav=rows[rows['phase']=='navigate']
    assert len(nav)>2
    loc=rows[rows['phase']=='localize'][-1]
    last=rows[-1]
    xy=np.c_[nav['x'],nav['y']]
    plan=np.loadtxt(folder/'path.csv',skiprows=1,delimiter=',')
    loc_error=np.hypot(nav['x']-nav['mx'],nav['y']-nav['my'])
    rmse=lambda x: np.sqrt(np.mean(x**2))
    segment=np.linalg.norm(np.diff(xy,axis=0),axis=1)
    middle=nav[np.abs(nav['x'])<=1.]
    stop_err=math.hypot(last['x']-2.5,last['y']-3.)
    gap=clearance(*xy.T)-.189
    crossed=bool(len(middle) and max(middle['y'])<1 and min(middle['y'])>-1 and last['x']>1)
    ok=res['result']=='SUCCEEDED' and crossed and gap.min()>0 and stop_err<.25
    log=(folder/'gz.log').read_text(errors='replace')
    return dict(trial=folder.name,planner=res['planner'],controller=res['controller'],
        action=res['result'],passed=ok,detour=crossed,plan_request_ms=res['planning_service_ms'],
        plan_m=res['planned_m'],actual_m=segment.sum(),sim_s=res['sim_s'],
        init_error_m=math.hypot(loc['x']-loc['mx'],loc['y']-loc['my']),
        localization_rmse_m=rmse(loc_error),tracking_rmse_m=rmse(distance_to_path(xy,plan)),
        final_error_m=stop_err,final_yaw_error_rad=abs(math.remainder(last['yaw']-math.pi/2,2*math.pi)),
        clearance_m=gap.min(),cross_y_m=nav['y'][np.argmin(abs(nav['x']))],
        samples=len(nav),max_gap_s=np.diff(nav['t']).max(),
        gz_exit139='exit code 139' in log)
def save(path,rows):
    with open(path,'w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader();w.writerows(rows)
def aggregate(root):
    rows=[metrics(p.parent) for p in sorted(root.glob('*/result.json'))]
    save(root/'trials.csv',rows)
    summary=[]
    for planner in ['navfn','astar']:
        for controller in ['RPP','DWB']:
            group=[r for r in rows if (r['planner'],r['controller'])==(planner,controller)]
            if not group:continue
            ok=[r for r in group if r['passed']]
            s=dict(planner=planner,controller=controller,runs=len(group),passed=len(ok))
            for key in ['plan_request_ms','plan_m','actual_m','sim_s','init_error_m','localization_rmse_m','tracking_rmse_m','final_error_m','clearance_m']:
                vals=[r[key] for r in ok]
                s[key+'_mean']=round(float(np.mean(vals)),5) if vals else ''
                s[key+'_sd']=round(float(np.std(vals,ddof=1)),5) if len(vals)>1 else ''
            summary.append(s)
    save(root/'summary.csv',summary)
if __name__=='__main__':aggregate(Path(sys.argv[1]))
