import xml.etree.ElementTree as ET
import numpy as np
walls=[]
for link in ET.parse('/opt/ros/jazzy/share/turtlebot4_gz_bringup/worlds/maze.sdf').findall(".//model[@name='obstacles']/link"):
    x,y,*_=map(float,link.findtext('pose').split())
    w,h,_=map(float,link.findtext('collision/geometry/box/size').split())
    walls.append((x,y,w/2,h/2))
def clearance(x,y):
    d=10-np.maximum(abs(x),abs(y))
    for a,b,u,v in walls:
        d=np.minimum(d,np.hypot(np.maximum(0,abs(x-a)-u),np.maximum(0,abs(y-b)-v)))
    return d
if __name__=='__main__':
    print(len(walls))
    for y in np.arange(9.5,-10,-1):
        print('%4.1f'%y,''.join('##' if d==0 else ' .' for d in clearance(np.arange(-9.5,10),y)))
