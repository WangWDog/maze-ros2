"""Port of ros2_ws8/src/nav_car/nav_car/Astar.py for Nav2 uint8 costmaps."""
import sys
import math
import heapq
import numpy as np

class Point:
    #存储代价信息并且可溯源的点
    def __init__(self, x, y):
        self.x = x
        self.y = y
        self.parent = None
        self.cost = sys.maxsize
        self.basecost=sys.maxsize

    def __eq__(self, __o):
        return self.x==__o.x and self.y==__o.y

    def dist(self, ptb):
        #计算到另一点的距离和角度欧氏距离
        dx=ptb.x-self.x 
        dy=ptb.y-self.y
        c=dx**2+dy**2
        rad=np.arctan2(dy,dx)  #-pi,pi
        return c**0.5, rad

class AStar:
    """8-neighbour Point search. Preserve Euclidean h, weight g by inflation."""
    def __init__(self, mp):
        self.map = mp
        self.size = mp.shape

    def IsValidPoint(self, x, y):
        return 0 <= x < self.size[1] and 0 <= y < self.size[0] and self.map[y,x] < 253

    def HeuristicCost(self, p, g):
        return math.hypot(g.x-p.x, g.y-p.y)

    def BuildPath(self, p):
        path = []
        while p is not None:
            path.append(p)
            p = p.parent
        self.path = path[::-1]
        return self.path

    def Run(self, s, g):
        self.path = []
        self.expanded = 0
        if not all(self.IsValidPoint(p.x,p.y) for p in (s,g)):
            return []
        s.parent = None
        s.basecost = 0.
        # One best known g per cell, lazy deletion of superseded heap entries.
        best = {(s.x,s.y):0.}
        queue = [(self.HeuristicCost(s,g),0,s)]
        seq = 0
        while queue:
            _,_,p = heapq.heappop(queue)
            if p.basecost > best[p.x,p.y]:
                continue
            self.expanded += 1
            if p == g:
                return self.BuildPath(p)
            for dx,dy in ((-1,0),(1,0),(0,-1),(0,1),(-1,-1),(1,-1),(-1,1),(1,1)):
                x,y = p.x+dx,p.y+dy
                if not self.IsValidPoint(x,y):
                    continue
                if dx and dy and not (self.IsValidPoint(x,p.y) and self.IsValidPoint(p.x,y)):
                    continue
                cost = p.basecost + math.hypot(dx,dy)*(1+float(self.map[y,x])/64.)
                if cost >= best.get((x,y), math.inf):
                    continue
                best[x,y] = cost
                q = Point(x,y)
                q.parent,q.basecost = p,cost
                q.cost = cost+self.HeuristicCost(q,g)
                seq += 1
                heapq.heappush(queue,(q.cost,seq,q))
        return []
