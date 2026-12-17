"""Audit each arrival using synchronized trajectory samples. No truth used by Nav2."""
from pathlib import Path
import numpy as np
import csv,json,math,sys,hashlib
from check import read,clearance
from metrics import distance_to_path
root=Path(__file__).resolve().parent
goals=json.loads((root/'stations.json').read_text())
def save(file,rows):
    if not rows:return
    with file.open('w',encoding='utf8',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader();w.writerows(rows)
def analyze(d):
    log=json.loads((d/'result.json').read_text())
    t=read(d)
    result=[];alltrack=[];loc=[];offset=log['attempts'][0]['t']
    previous=offset
    scans=[];tracks=[];paths=[]
    for i,b in enumerate(log['stations']):
        key,x,y,a=goals[i]
        assert key==b['key'] and b['goal']==[x,y,a]
        attempts=[j for j in log['attempts'] if j['tag'].startswith(key+'_')]
        assert attempts[-1]['result']=='SUCCEEDED'
        subset=t[(t['t']>=previous)&(t['t']<=b['scan_t'])]
        if not len(subset):break
        previous=b['scan_t']
        xy=np.c_[subset['x'],subset['y']]
        dt=np.diff(subset['t'],prepend=subset['t'][0])
        clearance_m=clearance(*xy.T)-.189
        locerr=np.hypot(subset['x']-subset['mx'],subset['y']-subset['my'])
        loc.extend(locerr)
        follow=[];turn_s=0.;slow_s=0.
        for attempt in attempts:
            path=np.loadtxt(d/(attempt['tag']+'.csv'),delimiter=',',skiprows=1)
            active=subset['phase']==attempt['tag']
            wide=active&(np.abs(subset['v'])<.02)
            slow_s+=dt[wide].sum()
            turn_s+=dt[wide&(np.abs(subset['w'])>.08)].sum()
            follow.extend(distance_to_path(xy[active],path))
            paths.append([round(attempt['t']-offset,3),key,path[::2].round(3).tolist()+[path[-1].round(3).tolist()]])
        alltrack.extend(follow)
        stop=subset[(subset['t']>b['arrival']+.5)&(subset['phase']=='stop_'+key)]
        assert len(stop)>8 and 0<=b['scan_t']-stop['t'][-1]<.15
        drift=np.hypot(np.ptp(stop['x']),np.ptp(stop['y']))
        enderr=float(np.linalg.norm(xy[-1]-[x,y]))
        angle=abs(math.remainder(subset['yaw'][-1]-a,math.tau))
        scan=np.loadtxt(d/('scan_'+key+'.csv'),delimiter=',',skiprows=1)
        ok=np.isfinite(scan[:,1])&(scan[:,1]>0)
        assert b['valid']==ok.sum() and b['scan_t']>b['arrival']+.8
        scans.append(scan[ok].round(3).tolist())
        row=dict(controller=log['controller'],station=key,attempts=len(attempts),
            pass_check=bool(enderr<.25 and angle<.38 and clearance_m.min()>0 and drift<.025),
            drive_s=sum(q['seconds'] for q in attempts),scan_s=b['scan_t']-offset,
            path_m=sum(q['plan_m'] for q in attempts),distance_m=np.linalg.norm(np.diff(xy,axis=0),axis=1).sum(),
            near_stop_s=slow_s,rotate_s=turn_s,tracking_cm=100*np.sqrt(np.mean(np.square(follow))),
            localization_cm=100*np.sqrt(np.mean(locerr**2)),peak_loc_cm=100*locerr.max(),
            goal_cm=100*enderr,heading_deg=math.degrees(angle),clearance_m=clearance_m.min(),
            scan_count=b['valid'],scan_min_m=b['nearest'],dwell_drift_mm=drift*1000)
        result.append({k:round(float(v),5) if isinstance(v,(float,np.floating)) else v for k,v in row.items()})
    if not result:return None
    g=lambda k:np.array([r[k] for r in result])
    summary=dict(controller=log['controller'],stops=len(result),passed=int(g('pass_check').sum()),retries=int(g('attempts').sum())-len(result),
        total_s=log['elapsed'],drive_s=g('drive_s').sum(),meters=g('distance_m').sum(),near_stop_s=g('near_stop_s').sum(),
        rotate_s=g('rotate_s').sum(),tracking_cm=100*np.sqrt(np.mean(np.square(alltrack))),
        localization_cm=100*np.sqrt(np.mean(np.square(loc))),mean_goal_cm=g('goal_cm').mean(),
        worst_goal_cm=g('goal_cm').max(),minimum_clearance_m=g('clearance_m').min())
    summary={k:round(float(v),4) if isinstance(v,(float,np.floating)) else v for k,v in summary.items()}
    save(d/'stations.csv',result)
    print(d,summary)
    for r in result:print(r['station'],r['pass_check'],r['goal_cm'],r['heading_deg'],r['clearance_m'],r['scan_count'])
    # Native time for inspection, lightly decimated pose samples for offline playback.
    ts=t[t['t']>=offset]
    q=ts[::2]
    track=np.c_[q['t']-offset,q['x'],q['y'],q['yaw'],q['mx'],q['my']].round(4).tolist()
    return dict(summary=summary,stations=result,scans=scans,track=track,paths=paths)
def main():
    sets=[analyze(root/d) for d in sys.argv[1:]]
    sets=[a for a in sets if a]
    save(root/'totals.csv',[x['summary'] for x in sets])
    save(root/'legs.csv',[s for x in sets for s in x['stations']])
    (root/'replay.json').write_text(json.dumps(dict(goals=goals,runs=sets),separators=(',',':'),allow_nan=False))
if __name__=='__main__':main()
