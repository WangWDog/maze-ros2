"""Offline only. Use Gazebo pose at the last sample before each stationary scan."""
from pathlib import Path
import csv, json, math, sys
import numpy as np
root=Path(__file__).resolve().parent
sys.path.insert(0,str(root.parent))
from geometry import clearance
out=root/'evaluation'
out.mkdir(exist_ok=True)
goals=json.loads((root.parent/'patrol/stations.json').read_text())
runs=sys.argv[1:] or ['A','A2','A3','Bv1','Bv2','Bv3']
rows=[]; totals=[]; trails={}; hashes={}
def save(name,data):
    with (out/name).open('w',newline='',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=data[0]);w.writeheader();w.writerows(data)
for name in runs:
    d=root/'experiment'/name
    if name.startswith("Bv"):assert (d/"dock_pose.txt").read_text().strip()=="19 2"
    result=json.loads((d/'result.json').read_text())
    assert result['controller']=='RPP' and result['planner']=='navfn'
    for line in (d/'inputs.sha256').read_text().splitlines():
        sha,path=line.split(maxsplit=1)
        assert hashes.setdefault(path,sha)==sha
    with (d/'trajectory.csv').open() as f:
        log=list(csv.DictReader(f))
    t,x,y,a=np.array([[float(q[k]) for q in log] for k in ('t','x','y','yaw')])
    phase=np.array([q['phase'] for q in log])
    assert np.all(np.diff(t)>0)
    docks={q['key']:q for q in result.get('dockings',[])}
    assert len(result['stations'])==7 and len(docks)==(6 if name.startswith('B') else 0)
    start=result['attempts'][0]['t']
    for (key,gx,gy,ga),s in zip(goals,result['stations']):
        assert s['key']==key and s['goal']==[gx,gy,ga]
        attempts=[q for q in result['attempts'] if q['tag'].startswith(key+'_')]
        assert attempts[-1]['result']=='SUCCEEDED'
        hit=(phase=='stop_'+key)&(t<=s['scan_t'])&(t>=s['arrival']+.5)
        i=np.flatnonzero(hit)[-1]
        drift=np.max(np.hypot(x[hit]-x[i],y[hit]-y[i]))
        error=math.hypot(x[i]-gx,y[i]-gy)
        angle=abs(math.remainder(a[i]-ga,2*math.pi))
        dock=docks.get(key,{})
        if dock: assert dock['success'] and dock['result']=='SUCCEEDED' and np.any(phase=='dock_'+key)
        assert s['valid']>20 and (d/('scan_'+key+'.csv')).is_file()
        rows.append(dict(run=name,group=name[0],key=key,goal_x=gx,goal_y=gy,goal_deg=math.degrees(ga),
            x=x[i],y=y[i],yaw_deg=math.degrees(a[i]),cm=100*error,deg=math.degrees(angle),
            within5=int(error<=.05),ok=int(error<.25 and angle<.38 and drift<.025 and s['scan_t']-t[i]<.2),
            scan_s=s['scan_t'],sample_s=t[i],drift_mm=drift*1000,valid=s['valid'],leg_s=s['scan_t']-start,
            nav_retries=len(attempts)-1,dock_s=dock.get('seconds',0),dock_retries=dock.get('retries',0)))
        start=s['scan_t']
        if key=='P3':
            mask=(t>=s['arrival']-9)&(t<=s['scan_t'])
            trails[name]=(t[mask]-s['arrival'],x[mask]-gx,y[mask]-gy,dock.get('start',0)-s['arrival'])
    totals.append(dict(run=name,total_s=result['elapsed'],nav_retries=len(result['attempts'])-7,
        dock_s=sum(q['seconds'] for q in docks.values()),min_clearance_m=float(np.min(clearance(x,y))-.189),
        max_gap_s=float(np.diff(t).max()),max_jump_m=float(np.hypot(np.diff(x),np.diff(y)).max())))
save('stations.csv',rows);save('runs.csv',totals)
summary=[]
for group in ('A','B'):
    for key in ['ALL']+[g[0] for g in goals[:-1]]:
        sample=[r for r in rows if r['group']==group and r['key']!='HOME' and key in ('ALL',r['key'])]
        if not sample:continue
        values=lambda k:np.array([r[k] for r in sample])
        summary.append(dict(group=group,key=key,n=len(sample),mean_cm=values('cm').mean(),sd_cm=values('cm').std(ddof=1) if len(sample)>1 else 0,
            max_cm=values('cm').max(),mean_deg=values('deg').mean(),within5=values('within5').sum(),ok=values('ok').sum(),mean_leg_s=values('leg_s').mean()))
        if key=='ALL':print(summary[-1])
save('summary.csv',summary)
for q in totals:print(q)

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
plt.rcParams.update({'font.family':['DejaVu Sans','Droid Sans Fallback'],'axes.unicode_minus':False,
    'axes.spines.top':False,'axes.spines.right':False,'axes.spines.left':False,
    'axes.edgecolor':'#ccd8dd','axes.labelcolor':'#415667','text.color':'#173448',
    'xtick.color':'#415667','ytick.color':'#415667','font.size':11})
colors=['#395997','#008272']
labels=['RPP','RPP + 非充电停靠']
def panel(title,sub,ratio):
    f,ax=plt.subplots(1,2,figsize=(13.5,5.6),gridspec_kw={'width_ratios':ratio})
    f.subplots_adjust(left=.075,right=.97,top=.73,bottom=.17,wspace=.22)
    f.text(.045,.91,title,fontsize=19)
    f.text(.045,.835,sub,fontsize=11,color='#536879')
    for j in range(2):
        f.text(.712,.93-j*.061,'●  '+labels[j],color=colors[j],fontsize=12)
    for b in ax:b.set_axisbelow(True);b.grid(axis='y',color='#e0e9ed');b.tick_params(length=0,pad=7)
    return f,ax
fig,axes=panel('六站停车精度  /  Maze','NavFn  ·  Gazebo 真值  ·  柱高为各站均值，圆点为各轮实测  ·  返航单独记录',[1,1])
for ax,col,title in zip(axes,['cm','deg'],['位置误差  (cm)','朝向绝对误差  (°)']):
    ax.set_title(title,loc='left',pad=14)
    for j,g in enumerate('AB'):
        for i in range(6):
            v=[r[col] for r in rows if r['group']==g and r['key']=='P'+str(i+1)]
            if not v:continue
            u=i+(j-.5)*.38
            ax.bar(u,np.mean(v),.335,color=colors[j],alpha=.91)
            ax.scatter(u+np.linspace(-.083,.083,len(v)),v,color='white',edgecolor=colors[j],s=24,zorder=3)
            ax.text(u,max(v)+.45,f'{np.mean(v):.1f}',ha='center',fontsize=9,color=colors[j])
    ax.set_xticks(range(6),['P'+str(i+1) for i in range(6)])
    ax.set_ylim(0,max(r[col] for r in rows if r['key']!='HOME')*1.18)
fig.savefig(out/'stations.png',dpi=180)
plt.close(fig)
fig,(ax,b)=panel('P3 末段轨迹与停车过程','相对目标坐标  ·  每条曲线代表一轮  ·  时间按各次停车采集开始时刻对齐',[1,1.55])
ax.set_title('目标附近的实际轨迹',loc='left',pad=12)
ax.set(xlim=(-35,15),ylim=(-35,15),xlabel='X 偏差 (cm)',ylabel='Y 偏差 (cm)',aspect='equal')
ax.grid(color='#e0e9ed')
ax.add_patch(plt.Circle((0,0),5,color='#db9f2f',alpha=.2))
ax.scatter(0,0,marker='+',s=140,color='#a35a00',zorder=7)
b.set_title('到目标的距离  (m)',loc='left',pad=12)
b.set(xlim=(-8,1.5),ylim=(0,None),xlabel='相对停车时间 (s)')
b.axvspan(0,1.5,color='#e8eeef')
b.axvline(0,color='#799398',ls='--',lw=1)
for name,(t,x,y,h) in trails.items():
    color=colors[int(name.startswith('B'))]
    ax.plot(x*100,y*100,color=color,lw=1.8,alpha=.8)
    ax.scatter(x[-1]*100,y[-1]*100,color=color,edgecolors='white',s=58,zorder=5)
    d=np.hypot(x,y)
    b.plot(t,d,color=color,lw=1.9,alpha=.83)
    if name.startswith('B'):b.scatter(h,np.interp(h,t,d),color=color,marker='D',s=38,edgecolor='white',zorder=5)
b.set_ylim(0,max(np.hypot(x,y)[t>=-8].max() for t,x,y,h in trails.values())*1.06)
fig.text(.075,.025,'左图圆点为停稳位置，黄色区域半径 5 cm。右图菱形为停靠控制开始时刻，灰色区间为停车采集。',fontsize=10,color='#526c79')
fig.savefig(out/'approach.png',dpi=180)
