import heapq
import random
import networkx as nx

class Vertex:
    def __init__(self, i, area=1):
        self._id = i
        self._area = area
        self._part = -1
        self._gain = 0
        self._locked = False
        self._nets = {}

    def reset(self, part):
        self._part = part
        self._gain = 0
        self._locked = False

    def __hash__(self):
        return hash(self._id)

    def __eq__(self, other):
        return self._id == other._id

    def __lt__(self, other):
        return self._id < other._id

    def __repr__(self):
        return f"Vertex({self._id})"

# Coarsen the graph by merging nodes based on degree
def coarsen_graph(V, E, edge_weights, vertex_areas):
    G = nx.Graph()
    G.add_edges_from(E)
    degree = {v: sum(edge_weights[(min(v, u), max(v, u))] for u in G.neighbors(v)) for v in G.nodes}
    degree_sorted = sorted(G.nodes, key=lambda x: degree[x], reverse=True)
    matched = set()
    super_vertices = {}
    for v in degree_sorted:
        if v not in matched:
            matched.add(v)
            super_vertices[v] = {v}
            for u in G.neighbors(v):
                if u not in matched:
                    matched.add(u)
                    super_vertices[v].add(u)
    new_edges = defaultdict(int)
    new_vertex_areas = {}
    for (u, v), weight in edge_weights.items():
        su = next((key for key, val in super_vertices.items() if u in val), u)
        sv = next((key for key, val in super_vertices.items() if v in val), v)
        if su != sv:
            new_edges[(min(su, sv), max(su, sv))] += weight
    V = list(super_vertices.keys())
    E = list(new_edges.keys())
    edge_weights = new_edges
    for sv, members in super_vertices.items():
        new_vertex_areas[sv] = sum(vertex_areas[v] for v in members)
    return V, E, super_vertices, edge_weights, new_vertex_areas

# Compute gains for each node based on the partition
def compute_gain(x):
    gain = 0
    for connected_vertices in x._nets.values():
        same_part = sum(1 for n in connected_vertices if n._part == x._part)
        opposite_part = len(connected_vertices) - same_part
        if same_part == len(connected_vertices):
            gain -= 1
        elif opposite_part == len(connected_vertices):
            gain += 1
    return gain

# Initialize A and B partitions
def initialize(V, A, B, nets):
    for v in V:
        v.reset(0 if v in A else 1)
        v._gain = 0
    for v in V:
        for connected_vertices in v._nets.values():
            same_part = sum(1 for u in connected_vertices if u._part == v._part)
            opposite_part = len(connected_vertices) - same_part
            if same_part == len(connected_vertices):
                v._gain -= 1
            elif opposite_part == len(connected_vertices):
                v._gain += 1

# Perform FM partitioning on the graph
def partitionFM(V, E, Amin, Amax):
    A = set(random.sample(V, len(V) // 2))
    B = set(V) - A
    def area(part):
        return sum(v._area for v in part)
    while not (Amin <= area(A) <= Amax):
        A = set(random.sample(V, random.randint(1, len(V) - 1)))
        B = set(V) - A
    #print(f'Initial A for FM partition : {area(A)}')
    #print(f'Initial B for FM partition : {area(B)}')
    midpoint = (Amin + Amax) / 2
    for net in E:
        for v in net:
            v._nets[v] = {u for u in net if u != v}
    initialize(V, A, B, E)
    S, G, Ag = [], [], []
    Ap, Bp = A.copy(), B.copy()
    heap_A = [(-v._gain, v) for v in A if not v._locked]
    heap_B = [(-v._gain, v) for v in B if not v._locked]
    heapq.heapify(heap_A)
    heapq.heapify(heap_B)
    while heap_A or heap_B:
        if heap_A and (not heap_B or heap_A[0][0] > heap_B[0][0]):
            _, x = heapq.heappop(heap_A)
        else:
            _, x = heapq.heappop(heap_B)
        if x._locked:
            continue
        if x._part == 0 and not (Amin <= area(Ap) - x._area <= Amax):
            continue
        if x._part == 1 and not (Amin <= area(Bp) - x._area <= Amax):
            continue
        x._locked = True
        S.append(x)
        G.append(x._gain)
        Ag.append((area(Ap) - x._area) if x._part == 0 else (area(Bp) - x._area))
        if x in Ap:
            x._part = 1
            Ap.remove(x)
            Bp.add(x)
        else:
            x._part = 0
            Bp.remove(x)
            Ap.add(x)
        for connected_vertices in x._nets.values():
            for v in connected_vertices:
                if not v._locked:
                    v._gain = compute_gain(v)
                    if v in A:
                        heapq.heappush(heap_A, (-v._gain, v))
                    else:
                        heapq.heappush(heap_B, (-v._gain, v))
    if G:
        for i in range(1, len(G)):
            G[i] += G[i - 1]
        maxGain = max(G)
        maxIndex = max(range(len(G)), key=lambda i: (G[i], -abs(Ag[i] - midpoint)))
        for s in S[0:maxIndex + 1]:
            if s in A:
                A.remove(s)
                B.add(s)
            else:
                B.remove(s)
                A.add(s)
    #print(f'Final A after FM partition : {area(A)}')
    #print(f'Final B after FM partition : {area(B)}')
    cut_size = sum(1 for net in E if any(v in A for v in net) and any(v in B for v in net))
    return ((A, B), cut_size)

# Perform FM partitioning on the graph with given partition as A and B
def partitionFM1(V, E, Amin, Amax, A, B):
    A = set(A)
    B = set(B)
    def area(part):
        return sum(v._area for v in part)
    while not (Amin <= area(A) <= Amax):
        A = set(random.sample(V, random.randint(1, len(V) - 1)))
        B = set(V) - A
    #print(f'Initial A for FM1 partition : {area(A)}')
    #print(f'Initial B for FM1 partition : {area(B)}')
    midpoint = (Amin + Amax) / 2
    for v in V:
        v._nets = {}
    for net in E:
        for v in net:
            v._nets[v] = {u for u in net if u != v}
    initialize(V, A, B, E)
    S, G, Ag = [], [], []
    Ap, Bp = A.copy(), B.copy()
    heap_A = [(-v._gain, v) for v in A if not v._locked]
    heap_B = [(-v._gain, v) for v in B if not v._locked]
    heapq.heapify(heap_A)
    heapq.heapify(heap_B)
    while heap_A or heap_B:
        if heap_A and (not heap_B or heap_A[0][0] > heap_B[0][0]):
            _, x = heapq.heappop(heap_A)
        else:
            _, x = heapq.heappop(heap_B)
        if x._locked:
            continue
        if x._part == 0 and not (Amin <= area(Ap) - x._area <= Amax):
            continue
        if x._part == 1 and not (Amin <= area(Bp) - x._area <= Amax):
            continue
        x._locked = True
        S.append(x)
        G.append(x._gain)
        Ag.append((area(Ap) - x._area) if x._part == 0 else (area(Bp) - x._area))
        if x in Ap:
            x._part = 1
            Ap.remove(x)
            Bp.add(x)
        else:
            x._part = 0
            Bp.remove(x)
            Ap.add(x)
        for connected_vertices in x._nets.values():
            for v in connected_vertices:
                if not v._locked:
                    v._gain = compute_gain(v)
                    if v in A:
                        heapq.heappush(heap_A, (-v._gain, v))
                    else:
                        heapq.heappush(heap_B, (-v._gain, v))
    if G:
        for i in range(1, len(G)):
            G[i] += G[i - 1]
        maxGain = max(G)
        maxIndex = max(range(len(G)), key=lambda i: (G[i], -abs(Ag[i] - midpoint)))
        for s in S[0:maxIndex + 1]:
            if s in A:
                A.remove(s)
                B.add(s)
            else:
                B.remove(s)
                A.add(s)
    #print(f'Final A after FM1 partition : {area(A)}')
    #print(f'Final B after FM1 partition : {area(B)}')
    cut_size = sum(1 for net in E if any(v in A for v in net) and any(v in B for v in net))
    return ((A, B), cut_size)

# Uncoarsen the graph
def uncoarsen_graph(super_vertices, A, B):
    fine_A, fine_B = set(), set()
    for v in A:
        fine_A.update(super_vertices.get(v, {v}))
    for v in B:
        fine_B.update(super_vertices.get(v, {v}))
    return fine_A, fine_B

def hier_part(N, E, c, s):
    # Main logic: Create graph, coarsen, partition, uncoarsen and refine the partition at each level
    V = [Vertex(i, area=1) for i in range(N)]
    E = [(V[u], V[v]) for u, v in E]
    edge_weights = {(u, v): 1 for u, v in E}
    vertex_areas = {v: v._area for v in V}
    V_coarse, E_coarse, super_vertices_list, edge_weights_list, vertex_areas_list = [], [], [], [], []
    V_coarse.append(V)
    E_coarse.append(E)
    edge_weights_list.append(edge_weights)
    vertex_areas_list.append(vertex_areas)
    for _ in range(c):
        V, E, super_vertices, edge_weights, vertex_areas = coarsen_graph(V, E, edge_weights, vertex_areas)
        V_coarse.append(V)
        E_coarse.append(E)
        super_vertices_list.append(super_vertices)
        edge_weights_list.append(edge_weights)
        vertex_areas_list.append(vertex_areas)
    #print(len(V_coarse[0]))
    #print(len(E_coarse[0]))
    Ama = max(vertex_areas_list[c][v] for v in V_coarse[c])
    Amax = (N / 2) * (1 + s)
    if Amax >= Ama:
        Amin = (N / 2) * (1 - s)
        Amax = (N / 2) * (1 + s)
    else:
        Amin = (N - Ama)
        Amax = Ama
    #print(f'Amin after {c} level coarsening : {Amin}')
    #print(f'Amax after {c} level coarsening : {Amax}')
    for v in V_coarse[c]:
        v._area = vertex_areas_list[c][v]
    (A, B), _ = partitionFM(V_coarse[c], E_coarse[c], Amin, Amax) ##
    #print('FM done')
    #print(f'Supervertices in A after FM : {len(A)}')
    #print(f'Supervertices in B after FM : {len(B)}')
    A, B = uncoarsen_graph(super_vertices_list[c-1], A, B) ##
    #print(f'Supervertices in A after uncoarsening : {len(A)}')
    #print(f'Supervertices in B after uncoarsening : {len(B)}')
    Ama = max(vertex_areas_list[c-1][v] for v in V_coarse[c-1])
    Amax = (N / 2) * (1 + s)
    if Amax >= Ama:
        Amin = (N / 2) * (1 - s)
        Amax = (N / 2) * (1 + s)
    else:
        Amin = (N - Ama)
        Amax = Ama
    #print(f'Amin after uncoarsening : {Amin}')
    #print(f'Amax after uncoarsening : {Amax}')
    for v in V_coarse[c-1]:
        v._area = vertex_areas_list[c-1][v]
    (A, B), _ = partitionFM1(V_coarse[c-1], E_coarse[c-1], Amin, Amax, A, B)  ##
    #print('FM1 done')
    #print(f'Supervertices in A after FM1 : {len(A)}')
    #print(f'Supervertices in B after FM1 : {len(B)}')
    for i in range(c - 2, -1, -1):
        A, B = uncoarsen_graph(super_vertices_list[i], A, B)
        #print(f'Supervertices in A after uncoarsening : {len(A)}')
        #print(f'Supervertices in B after uncoarsening : {len(B)}')
        for v in V_coarse[i]:
            v._area = vertex_areas_list[i][v]
        Ama = max(vertex_areas_list[i][v] for v in V_coarse[i])
        Amax = (N / 2) * (1 + s)
        if Amax >= Ama:
            Amin = (N / 2) * (1 - s)
            Amax = (N / 2) * (1 + s)
        else:
            Amin = (N - Ama)
            Amax = Ama
        #print(f'Amin after uncoarsening : {Amin}')
        #print(f'Amax after uncoarsening : {Amax}')
        (A, B), _ = partitionFM1(V_coarse[i], E_coarse[i], Amin, Amax, A, B)
        #print('FM1 done')
        #print(f'Supervertices in A after FM1 : {len(A)}')
        #print(f'Supervertices in B after FM1 : {len(B)}')
    sol = [0] * N
    for v in B:
        sol[v._id] = 1
    return sol
