import math
import random
import copy
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

class Module:
    def __init__(self, name, area, aspect_ratios):
        self._name = name
        self._area = area
        self._xy = [(math.sqrt(area * r), math.sqrt(area / r)) for r in aspect_ratios]
    def __repr__(self):
        return f"'{self._name} area:{self._area} xy:{self._xy}'"

class SeqPair:
    def __init__(self, modules):
        self._pos = [i for i in range(len(modules))]  
        self._neg = [i for i in range(len(modules))] 
        self._ap = [0 for i in range(len(modules))]
        self._coords = [(0, 0) for i in range(len(modules))] 
        self._w = 0 
        self._h = 0 

    def perturb(self, modules):
        choice = random.choice(["M1", "M2", "M3"])
        if choice == "M1":
            i, j = random.sample(range(len(self._pos)), 2)
            self._pos[i], self._pos[j] = self._pos[j], self._pos[i]
        elif choice == "M2":
            i, j = random.sample(range(len(self._pos)), 2)
            self._pos[i], self._pos[j] = self._pos[j], self._pos[i]
            a, b = self._pos[i], self._pos[j]
            ia, ib = self._neg.index(a), self._neg.index(b)
            self._neg[ia], self._neg[ib] = self._neg[ib], self._neg[ia]
        elif choice == "M3":
            i = random.randint(0, len(modules) - 1)
            if len(modules[i]._xy) > 1:
                available_ratios = list(range(len(modules[i]._xy)))
                available_ratios.remove(self._ap[i])
                self._ap[i] = random.choice(available_ratios)
        return self

    def costEval(self, modules, ARmin, ARmax):
        HCG = []
        VCG = []     
        for i in range(len(self._pos)):
            for j in range(i + 1, len(self._pos)):
                a, b = self._pos[i], self._pos[j]
                ap, bp = self._pos.index(a), self._pos.index(b)
                an, bn = self._neg.index(a), self._neg.index(b)
                if ap < bp and an < bn:
                    HCG.append((a, b))  # a → b (a must be left of b)
                elif ap > bp and an > bn:
                    HCG.append((b, a))  # b → a (b must be left of a)
                if ap < bp and an > bn:
                    VCG.append((b, a))  # b → a (b must be below a)
                elif ap > bp and an < bn:
                    VCG.append((a, b))  # a → b (a must be below b)
        s = len(self._pos)
        t = len(self._pos) + 1
        for i in range(len(self._pos)):
            HCG.append((s, self._pos[i]))  
            HCG.append((self._pos[i], t)) 
            VCG.append((s, self._pos[i])) 
            VCG.append((self._pos[i], t))  

        def calculate_coordinates(graph, is_horizontal):
            N = len(self._pos)
            source = N  
            sink = N + 1 
            parent = [[] for _ in range(N+2)]  
            children = [[] for _ in range(N+2)] 
            for (a, b) in graph:
                parent[b].append(a)
                children[a].append(b)
            coords = [0] * (N + 2)
            stack = [i for i in range(N+2) if len(parent[i]) == 0]
            while stack:
                curr = stack.pop()
                for c in children[curr]:
                    if is_horizontal:
                        coords[c] = max(coords[c], coords[curr] + (modules[curr]._xy[self._ap[curr]][0] if (0 <= curr < N) else 0))
                    else:
                        coords[c] = max(coords[c], coords[curr] + (modules[curr]._xy[self._ap[curr]][1] if (0 <= curr < N) else 0))
                    parent[c].remove(curr)
                    if len(parent[c]) == 0:
                        stack.append(c)
            return coords

        x = calculate_coordinates(HCG, is_horizontal=True)
        y = calculate_coordinates(VCG, is_horizontal=False)
        self._w = max([x[i] + modules[i]._xy[self._ap[i]][0] for i in range(len(self._pos))])
        self._h = max([y[i] + modules[i]._xy[self._ap[i]][1] for i in range(len(self._pos))])
        self._coords = [(x[i], y[i]) for i in range(len(self._pos))]

        # **Aspect Ratio Constraint**
        aspect_ratio = self._w / self._h
        if aspect_ratio < ARmin or aspect_ratio > ARmax:
            return float('inf')  # Reject invalid solutions

        return self._w * self._h


def accept(delC, T):
    if delC <= 0:
        return True
    return random.random() < math.exp(-delC / T)

def simulated_annealing(Tmin, Tmax, N, alpha, S, modules, ARmin, ARmax, plot):
    assert alpha < 1. and Tmin < Tmax
    T = Tmax
    C = S.costEval(modules, ARmin, ARmax)  # Pass ARmin & ARmax
    minC = C
    minS = copy.deepcopy(S) 
    Clist = []
    Temp = []
    while T > Tmin:
        for i in range(N):
            Snew = S.perturb(modules)
            Cnew = Snew.costEval(modules, ARmin, ARmax)  # Ensure constraint is applied
            if accept(Cnew - C, T) and Cnew != float('inf'):  # Reject invalid solutions
                C, S = Cnew, Snew
                if Cnew < minC:
                    minC, minS = Cnew, copy.deepcopy(Snew)
            Clist.append(Cnew)
            Temp.append(T)
        T *= alpha
    if plot:
        plt.plot(Temp, Clist)
        plt.xlim(max(Temp), min(Temp))
        plt.xscale('log')
        plt.show()
    return minS, minC


def sp_floorplan(modules, ARmin, ARmax):
    S = SeqPair(modules)
    Tmax = sum([m._area for m in modules])
    Smin, Cmin = simulated_annealing(1, Tmax, 100, 0.9, S, modules, ARmin, ARmax, False)
    assert len(Smin._coords) == len(Smin._ap) == len(modules)
    sol = [(Smin._coords[i], modules[i]._xy[Smin._ap[i]], modules[i]._name) for i in range(len(modules))]
    return sol, Cmin

def plot(coords):
    fig, ax = plt.subplots()
    ax.plot([0, 0])
    ax.set_aspect('equal')
    ax.set_xlim(0, max([r[0][0] + r[1][0] for r in coords]))
    ax.set_ylim(0, max([r[0][1] + r[1][1] for r in coords]))
    for i, r in enumerate(coords):
        match i % 4:
            case 3: hatch, color = '/+', 'red'
            case 2: hatch, color = '///', 'green'
            case 1: hatch, color = '/\\//\\//\\/', 'blue'
            case _: hatch, color = '\\', 'gray'
        ax.add_patch(Rectangle(r[0], r[1][0], r[1][1],
                               edgecolor=color, facecolor=color,
                               hatch=hatch, fill=False, lw=2))
        ax.text(r[0][0] + r[1][0] // 2, r[0][1] + r[1][1] // 2, r[2], fontsize=8)
    plt.show()
