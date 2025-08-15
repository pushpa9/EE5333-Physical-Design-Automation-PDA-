import numpy as np
import matplotlib.pyplot as plt
import LEFDEFParser
import time

class SimPLPlacer:
    def __init__(self, V, bbox):
        self.V = V
        self.bbox = bbox
        self.alpha = 0.01
        self.upper = [(v._comp.location().x, v._comp.location().y) for v in V]
        self.lower = self.upper.copy()
        
    def _clamp(self, x, y, dim):
        return (
            max(self.bbox[0][0], min(x, self.bbox[1][0] - dim[0])),
            max(self.bbox[0][1], min(y, self.bbox[1][1] - dim[1]))
        )

    def _density_gradient(self, grid_size=50):
        w = self.bbox[1][0] - self.bbox[0][0]
        h = self.bbox[1][1] - self.bbox[0][1]
        grid = np.zeros((grid_size, grid_size))
        for v in self.V:
            x_norm = (v._comp.location().x - self.bbox[0][0])/w
            y_norm = (v._comp.location().y - self.bbox[0][1])/h
            i = min(int(x_norm*grid_size), grid_size-1)
            j = min(int(y_norm*grid_size), grid_size-1)
            grid[i,j] += 1
        grad_x = np.zeros_like(grid)
        grad_y = np.zeros_like(grid)
        grad_x[1:-1,:] = grid[2:,:] - grid[:-2,:]
        grad_y[:,1:-1] = grid[:,2:] - grid[:,:-2]
        return grad_x, grad_y

    def _global_solve(self):
        grad_x, grad_y = self._density_gradient()
        grid_size = grad_x.shape[0]
        w = self.bbox[1][0] - self.bbox[0][0]
        h = self.bbox[1][1] - self.bbox[0][1]
        for v in self.V:
            x_norm = (v._comp.location().x - self.bbox[0][0])/w
            y_norm = (v._comp.location().y - self.bbox[0][1])/h
            i = min(int(x_norm*grid_size), grid_size-1)
            j = min(int(y_norm*grid_size), grid_size-1)
            norm = np.sqrt(grad_x[i,j]**2 + grad_y[i,j]**2) + 1e-6
            dx = -self.alpha * grad_x[i,j] / norm * w / grid_size
            dy = -self.alpha * grad_y[i,j] / norm * h / grid_size
            new_x, new_y = self._clamp(
                v._comp.location().x + int(dx),
                v._comp.location().y + int(dy),
                v._dim
            )
            v._comp.setLocation(new_x, new_y)

    def _partition_solve(self):
        mid_x = (self.bbox[0][0] + self.bbox[1][0])//2
        mid_y = (self.bbox[0][1] + self.bbox[1][1])//2
        partitions = [
            (self.bbox[0], (mid_x, mid_y)),
            ((mid_x, self.bbox[0][1]), (self.bbox[1][0], mid_y)),
            ((self.bbox[0][0], mid_y), (mid_x, self.bbox[1][1])),
            ((mid_x, mid_y), self.bbox[1])
        ]
        for p_bbox in partitions:
            p_cells = [
                v for v in self.V
                if p_bbox[0][0] <= v._comp.location().x < p_bbox[1][0] and
                p_bbox[0][1] <= v._comp.location().y < p_bbox[1][1]
            ]
            for v in p_cells:
                new_x, new_y = self._clamp(
                    v._comp.location().x + np.random.randint(-50,50),
                    v._comp.location().y + np.random.randint(-50,50),
                    v._dim
                )
                v._comp.setLocation(new_x, new_y)

    def run(self):
        self._global_solve()
        self._partition_solve()
        self.alpha *= 0.9

def solveIter(V, bbox, outfile, d, Vdict, Pdict):
    simpl = SimPLPlacer(V, bbox)
    simpl.run()
    oCost = overlapCost(V)
    hCost = hpwlCost(d.nets(), Vdict, Pdict, V)
    print(f"Overlap: {oCost:.2f}, HPWL: {hCost:.2f}, Total: {0.1*oCost + hCost:.2f}")
    d.writeDEF(f"{outfile}.def")
    plot(V, bbox)

def overlap(p1, p2):
    xd = max(min(p1[2] - p2[0], p2[2] - p1[0]), 0)
    yd = max(min(p1[3] - p2[1], p2[3] - p1[1]), 0)
    return xd * yd * 1.e-6

def overlapCost(V):
    overlapArea = 0.
    P = [(v._comp.location().x, v._comp.location().y, v._comp.location().x + v._dim[0], v._comp.location().y + v._dim[1]) for v in V]
    for i in range(len(P)):
        for j in range(i + 1, len(P)):
            overlapArea += overlap(P[i], P[j])
    return overlapArea

def hpwlCost(nets, Vdict, Pdict, V):
    hpwl = 0.
    for n in nets:
        minx, miny = 1.e20, 1.e20
        maxx, maxy = -1.e20, -1.e20
        for p in n.pins():
            if p[0] != 'PIN':
                assert(p[0] in Vdict)
                v = V[Vdict[p[0]]]
                pos = (v._comp.location().x + v._dim[0]//2, v._comp.location().y + v._dim[1])
            else:
                assert(p[1] in Pdict)
                pos = (Pdict[p[1]].x, Pdict[p[1]].y)
            minx = min(minx, pos[0])
            maxx = max(maxx, pos[0])
            miny = min(miny, pos[1])
            maxy = max(maxy, pos[1])
        hpwl += ((maxx - minx) + (maxy - miny)) * 1.e-3
    return hpwl

# Plot the placement
def plot(V, bbox):
    plt.figure(figsize=(10, 8))
    xs = [v._comp.location().x for v in V]
    ys = [v._comp.location().y for v in V]
    plt.scatter(xs, ys, s=10, alpha=0.6)
    plt.xlim(bbox[0][0], bbox[1][0])
    plt.ylim(bbox[0][1], bbox[1][1])
    plt.title("Cell Placement")
    plt.xlabel("X Coordinate")
    plt.ylabel("Y Coordinate")
    plt.grid(True)
    plt.show()

def place(deffile, leffile, outfile, num_iter=4):
    # load LEF file for cell dimensions
    l = LEFDEFParser.LEFReader()
    dimLookup = dict()
    if leffile:
        l.readLEF(leffile)
        dimLookup = {m.name(): (m.xdim(), m.ydim()) for m in l.macros()}

    d = LEFDEFParser.DEFReader()
    d.readDEF(deffile)
    chip_bbox = d.bbox()
    V = [Vertex(c, dimLookup[c.macro()]) for c in d.components()]
    for i in range(len(V)):
        V[i]._index = i
    Vdict = {V[i]._comp.name(): i for i in range(len(V))}

    P = [p.origin() for p in d.pins()]
    Pdict = {d.pins()[i].name(): P[i] for i in range(len(P))}

    for n in d.nets():
        u = list()
        pins = list()
        for p in n.pins():
            if p[0] != 'PIN':
                assert(p[0] in Vdict)
                u.append(Vdict[p[0]])
            else:
                assert(p[1] in Pdict)
                pins.append(Pdict[p[1]])
        for i in range(len(u)):
            for p in pins:
                V[u[i]]._pinNbrs.append(p)
            for j in range(i + 1, len(u)):
                V[u[i]]._nbrs.append(V[u[j]])
                V[u[j]]._nbrs.append(V[u[i]])

    bb = ((chip_bbox.ll.x, chip_bbox.ll.y), (chip_bbox.ur.x, chip_bbox.ur.y))
    solveIter(V, bb, outfile, d, Vdict, Pdict)
    d.writeDEF(outfile)