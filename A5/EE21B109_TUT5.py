import math
import heapq as hq

class Vertex:
  def __init__(self, x, y, cost=math.inf, h=0, parent=None, nbrs=None):
    self._xy = (x, y)
    self._cost = cost
    self._h = h
    self._parent = parent
    self._nbrs = nbrs if nbrs is not None else []
  def f(self):
    return self._cost + self._h
  def __lt__(self, other):
    if self.f() == other.f():
      return self._cost > other._cost
    return self.f() < other.f()
  def __eq__(self, other):
    return self._xy == other._xy
  def __hash__(self):
    return hash(self._xy)
  def __repr__(self):
    return f'(xy:{self._xy}, cost:{self._cost})'

def dist(u, v):
  return abs(u._xy[0] - v._xy[0]) + abs(u._xy[1] - v._xy[1])

def astar(V, s, t):
    for v in V:
        v._cost, v._h, v._parent = math.inf, dist(v, t), None
    s._cost = 0
    s._h = dist(s, t)
    open_set = []
    hq.heappush(open_set, s)
    closed_set = set()
    while open_set:
        u = hq.heappop(open_set)
        if u == t:
            break
        if u in closed_set:
            continue
        closed_set.add(u)
        for v in u._nbrs:
            if v in closed_set:
                continue
            new_cost = u._cost + dist(u, v)
            if new_cost < v._cost:
                v._cost = new_cost
                v._parent = u
                hq.heappush(open_set, v)

    # Reconstruct path
    path = [t]
    while path[-1]._parent is not None:
        path.append(path[-1]._parent)
    return path[::-1]