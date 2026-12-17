"""Plot saved ROS grids and measured trajectories without altering any map."""
import sys,yaml,csv
from pathlib import Path
import numpy as np
from PIL import Image
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
from matplotlib.ticker import MultipleLocator
def base(ax,path):
    cfg=yaml.safe_load(path.read_text())
    m=np.array(Image.open(path.parent/cfg['image']))
    x,y,_=cfg['origin'];r=cfg['resolution']
    ax.imshow(np.where(m<55,0,np.where(m>245,2,1)),extent=(x,x+m.shape[1]*r,y,y+m.shape[0]*r),
              cmap=ListedColormap(['#132e43','#c3cfd7','#fcfcfa']),vmin=0,vmax=2,interpolation='nearest')
    ax.set(xlabel='x (m)',ylabel='y (m)',aspect='equal')
    ax.spines[:].set_visible(False)
    ax.grid(alpha=.14)
    ax.xaxis.set_major_locator(MultipleLocator(2))
    ax.yaxis.set_major_locator(MultipleLocator(2))
def survey(path,main,extra):
    fig,ax=plt.subplots(figsize=(8,8),layout='constrained')
    base(ax,path)
    for d,c,label in [(main,'#007f89','Main survey'),(extra,'#dd631e','Supplementary survey')]:
        m=np.genfromtxt(d/'survey.csv',delimiter=',',names=True)
        ax.plot(m['x'],m['y'],color=c,linewidth=1.6,label=label,alpha=.86)
    ax.scatter(0,0,c='#7f2758',marker='*',s=95,zorder=5,label='Origin')
    ax.set_title('TurtleBot 4   /   Maze SLAM',loc='left',weight='bold',pad=14)
    ax.legend(loc='lower center',bbox_to_anchor=(.5,1.055),ncol=3,frameon=False)
    fig.savefig(path.parent/'survey.png',dpi=190)
    plt.close(fig)
def compare(path,root):
    fig,axes=plt.subplots(2,2,figsize=(12,8),layout='constrained')
    for ax,(planner,controller) in zip(axes.flat,[('navfn','RPP'),('navfn','DWB'),('astar','RPP'),('astar','DWB')]):
        base(ax,path)
        ax.set(xlim=(-4.4,4.4),ylim=(-1.3,4))
        ax.xaxis.set_major_locator(MultipleLocator(1))
        ax.yaxis.set_major_locator(MultipleLocator(1))
        ax.set_title(('NavFn' if planner=='navfn' else 'A*')+'  /  '+controller,loc='left',weight='bold')
        for i,d in enumerate(sorted(root.glob('*_'+planner+'_'+controller))):
            if not d.is_dir():continue
            plan=np.loadtxt(d/'path.csv',delimiter=',',skiprows=1)
            if i==0:ax.plot(*plan.T,color='#142e44',ls='--',lw=1.8,label='Plan')
            track=np.genfromtxt(d/'trajectory.csv',delimiter=',',names=True,dtype=None,encoding='utf8')
            track=track[track['phase']=='navigate']
            ax.plot(track['x'],track['y'],lw=1.35,color=['#e06624','#007e83','#88518a'][i%3],label='Run '+str(i+1))
        ax.scatter([-2.5,2.5],[3,3],color=['#157653','#b92b42'],s=50,zorder=6)
        ax.legend(frameon=False,fontsize=8,loc='lower center',ncol=4)
    fig.savefig(root/'comparison.png',dpi=180)
    plt.close(fig)
if __name__=='__main__':
    path=Path(sys.argv[1])
    survey(path,Path(sys.argv[2]),path.parent)
    if len(sys.argv)>3:compare(path,Path(sys.argv[3]))
