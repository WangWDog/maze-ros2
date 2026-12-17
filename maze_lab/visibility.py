import numpy as np
from scipy import ndimage as nd
from geometry import clearance
from route import route
a=np.arange(-9.975,10,.05)
x,y=np.meshgrid(a,a)
d=clearance(x,y)
labels,_=nd.label(d>.22)
free=labels==labels[200,200]
seen=np.zeros_like(free)
theta=np.linspace(0,2*np.pi,720)
dr=np.arange(0,12,.04)
u=(np.cos(theta)[:,None]*dr)/.05
v=(np.sin(theta)[:,None]*dr)/.05
for p,q in zip(route,route[1:]):
    for xx,yy in np.linspace(p,q,2+int(np.linalg.norm(np.subtract(p,q))/.45)):
        i=np.floor(u+(xx+10)/.05).astype(int)
        j=np.floor(v+(yy+10)/.05).astype(int)
        mask=(i>=0)&(i<400)&(j>=0)&(j<400)
        i=i.clip(0,399);j=j.clip(0,399)
        m=np.logical_and.accumulate(mask&(d[j,i]>0),axis=1)
        seen[j[m],i[m]]=True
islands,n=nd.label(free&~nd.binary_dilation(seen))
print(seen[free].mean())
for k in np.argsort(np.bincount(islands.ravel())[1:])[::-1][:10]+1:
    m=islands==k
    print(round(m.sum()*.0025,2),round(x[m].mean(),2),round(y[m].mean(),2))
