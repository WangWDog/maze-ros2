import math
import numpy as np
from astar_ws8 import AStar,Point
from geometry import clearance
from route import route
from extra import route as extra
for r in (route,extra):
    for p,q in zip(r,r[1:]):
        assert clearance(*np.linspace(p,q,200).T).min()>.32,(p,q)
def search(grid):
    return AStar(grid).Run(Point(0,0),Point(grid.shape[1]-1,grid.shape[0]-1))
assert not search(np.array([[0,253],[254,0]]))
assert not search(np.array([[0,255,0]]))
assert not search(np.array([[254,0]]))
assert len(search(np.zeros((1,1))))==1
assert math.isclose(search(np.zeros((6,7)))[-1].basecost,5*math.sqrt(2)+1)
grid=np.zeros((8,8))
grid[1:7,3]=252
assert not any(grid[p.y,p.x] for p in search(grid))
print('route clearance and A* checks passed')
