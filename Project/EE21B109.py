from typing import Dict, List, Set, Tuple, Any
import heapq
import math
from collections import defaultdict
import LEFDEFParser as LDP
from LEFDEFParser import Rect

Node = Tuple[str, int, int]  # (layer, x, y)

VIA_PENALTY = 1
MIN_VIA_SPACING = 1.6
LAYER_CHANGE_PENALTY = 1

def detailed_route(input_def: str, input_lef: str, input_guide: str, output_def: str):

    # Read LEF and DEF files
    lef_reader = LDP.LEFReader()
    lef_reader.readLEF(input_lef)
    def_reader = LDP.DEFReader()
    def_reader.readDEF(input_def)

    # Parse routing guides
    routing_guides = load_routing_guides(input_guide)

    # Create dictionaries for quick access
    layer_info = {layer.name(): layer for layer in lef_reader.layers()}
    macro_data = {macro.name(): macro for macro in lef_reader.macros()}
    component_map = {component.name(): component for component in def_reader.components()}
    net_objects = {net.name(): net for net in def_reader.nets()}

    # Collect pin locations
    pin_locations = defaultdict(list)
    for pin in def_reader.pins():
        pin_locations[pin.name()].append(pin.origin())

    # Define desired layers and their properties
    desired_layers = ['met1', 'met2', 'met3', 'met4', 'met5','li1']
    # Define layers here, making it local to detailed_route
    layers = [L for L in desired_layers if L in layer_info]
    layer_directions = {
        'met1': 'HORIZONTAL',
        'met2': 'VERTICAL',
        'met3': 'HORIZONTAL',
        'met4': 'VERTICAL',
        'met5': 'HORIZONTAL',
        'li1': 'VERTICAL',

    }
    layer_spacing = {L: layer_info[L].spacing() for L in layers}
    layer_width = {L: layer_info[L].width() for L in layers}

    # Extract track information
    tracks = {}
    for L in layers:
        if layer_directions[L] == 'HORIZONTAL':
            y_tracks = sorted(
                g.x + j * g.step
                for g in def_reader.tracks()[L] if g.orient == 'Y'
                for j in range(g.num)
            )
            tracks[L] = y_tracks
        else:
            x_tracks = sorted(
                g.x + i * g.step
                for g in def_reader.tracks()[L] if g.orient == 'X'
                for i in range(g.num)
            )
            tracks[L] = x_tracks

    # Create nodes for each layer
    # Define grid_nodes here, making it local to detailed_route
    grid_nodes = {}
    for idx, L in enumerate(layers):
        current_tracks = tracks[L]
        grid_nodes[L] = set()
        via_layers = []
        if idx > 0:
            via_layers.append(layers[idx - 1])
        if idx < len(layers) - 1:
            via_layers.append(layers[idx + 1])

        if layer_directions[L] == 'HORIZONTAL':
            partner_x = set()
            for partner in via_layers:
                if layer_directions[partner] == 'VERTICAL':
                    partner_x.update(tracks[partner])
            for y in current_tracks:
                for x in sorted(partner_x):
                    grid_nodes[L].add((L, x, y))
        else:
            partner_y = set()
            for partner in via_layers:
                if layer_directions[partner] == 'HORIZONTAL':
                    partner_y.update(tracks[partner])
            for x in current_tracks:
                for y in sorted(partner_y):
                    grid_nodes[L].add((L, x, y))

    # Build routing graph
    # Define routing_graph here, making it local to detailed_route
    routing_graph = defaultdict(list)
    for L in layers:
        if layer_directions[L] == 'HORIZONTAL':
            nodes_by_y = defaultdict(list)
            for node in grid_nodes[L]:
                _, x, y = node
                nodes_by_y[y].append((x, y))
            for y, node_list in nodes_by_y.items():
                node_list.sort()
                for i in range(len(node_list) - 1):
                    x1 = node_list[i][0]
                    x2 = node_list[i + 1][0]
                    node1 = (L, x1, y)
                    node2 = (L, x2, y)
                    routing_graph[node1].append(node2)
                    routing_graph[node2].append(node1)
        else:
            nodes_by_x = defaultdict(list)
            for node in grid_nodes[L]:
                _, x, y = node
                nodes_by_x[x].append((x, y))
            for x, node_list in nodes_by_x.items():
                node_list.sort(key=lambda pos: pos[1])
                for i in range(len(node_list) - 1):
                    y1 = node_list[i][1]
                    y2 = node_list[i + 1][1]
                    node1 = (L, x, y1)
                    node2 = (L, x, y2)
                    routing_graph[node1].append(node2)
                    routing_graph[node2].append(node1)

        for other_L in layers:
            if other_L == L:
                continue
            common_positions = set((node[1], node[2]) for node in grid_nodes[L]) & set((node[1], node[2]) for node in grid_nodes[other_L])
            for pos in common_positions:
                x, y = pos
                node_L = (L, x, y)
                node_other = (other_L, x, y)
                if node_L in grid_nodes[L] and node_other in grid_nodes[other_L]:
                    routing_graph[node_L].append(node_other)
                    routing_graph[node_other].append(node_L)


    # Handle obstructions
    obstructed_nodes = {L: set() for L in layers}
    # Initialize "vias" key in obstructed_nodes
    obstructed_nodes["vias"] = set()

    for component in def_reader.components():
        macro = macro_data.get(component.macro())
        if not macro or not hasattr(macro, 'obstructions'):
            continue

        comp_x = component.location().x
        comp_y = component.location().y
        orient = component.orient()
        for L, rects in macro.obstructions().items():
            if L not in layers:
                continue

            if layer_directions[L] == 'HORIZONTAL':
                partner_tracks = set()
                for other_L in layers:
                    if layer_directions[other_L] == 'VERTICAL' and abs(layers.index(L) - layers.index(other_L)) == 1:
                        partner_tracks.update(tracks[other_L])
                layer_tracks = tracks[L]
            else:
                partner_tracks = set()
                for other_L in layers:
                    if layer_directions[other_L] == 'HORIZONTAL' and abs(layers.index(L) - layers.index(other_L)) == 1:
                        partner_tracks.update(tracks[other_L])
                layer_tracks = tracks[L]

            for r in rects:
                llx = r.ll.x + comp_x
                lly = r.ll.y + comp_y
                urx = r.ur.x + comp_x
                ury = r.ur.y + comp_y
                if orient in ['FN', 'FS']:
                    llx, urx = comp_x - urx, comp_x - llx
                if orient in ['FS', 'S']:
                    lly, ury = comp_y - ury, comp_y - lly

                x1 = min(llx, urx)
                x2 = max(llx, urx)
                y1 = min(lly, ury)
                y2 = max(lly, ury)

                if layer_directions[L] == 'HORIZONTAL':
                    blocked_y = [y for y in layer_tracks if y1 <= y <= y2]
                    blocked_x = [x for x in partner_tracks if x1 <= x <= x2]
                    for x in blocked_x:
                        for y in blocked_y:
                            obstructed_nodes[L].add((L, x, y))
                else:
                    blocked_x = [x for x in layer_tracks if x1 <= x <= x2]
                    blocked_y = [y for y in partner_tracks if y1 <= y <= y2]
                    for x in blocked_x:
                        for y in blocked_y:
                            obstructed_nodes[L].add((L, x, y))

    # Routing logic
    for net_name in net_objects:
        net_obj = net_objects[net_name]
        guides = routing_guides.get(net_name, [])
        origins = get_pin_locations(net_name, net_obj, pin_locations, component_map, macro_data)
        if len(origins) < 2:
            continue
        # Pass necessary variables to find_nearest_node
        snapped_points = [find_nearest_node(o[0], o[1], guides, net_name, layers, grid_nodes) for o in origins]
        # Pass necessary variables to find_route
        for start, goal in zip(snapped_points, snapped_points[1:]):
            path = find_route(start, goal, guides, net_name, obstructed_nodes, layers, routing_graph, grid_nodes)
            if not path:
                break
            # Pass necessary variables to add_route_to_net
            add_route_to_net(path, net_obj)
            first_layer = path[0][0]
            sp = layer_spacing[first_layer]
            track_coords = tracks[first_layer]
            pitch = track_coords[1] - track_coords[0] if len(track_coords) > 1 else sp # Handle case with only one track
            halo = math.ceil(sp / pitch) if pitch != 0 else 0 # Avoid division by zero
            for node in path:
                L, x, y = node
                # Ensure the layer exists in obstructed_nodes
                if L not in obstructed_nodes:
                    obstructed_nodes[L] = set()

                for di in range(-halo, halo + 1):
                    for dj in range(-halo, halo + 1):
                        new_x = x + di * pitch
                        new_y = y + dj * pitch
                        obstructed_nodes[L].add((L, new_x, new_y))

    def_reader.writeDEF(output_def)

def load_routing_guides(filename: str) -> Dict[str, List[Dict[str, Any]]]:

    guides = {}
    with open(filename) as f:
        lines = [line.strip() for line in f if line.strip() and not line.startswith('#')]
    i = 0
    while i < len(lines):
        net = lines[i]
        i += 1
        if lines[i] != '(':
            raise ValueError(f"Expected '(' after net name at line {i}")
        i += 1
        rects = []
        while lines[i] != ')':
            parts = lines[i].split()
            if len(parts) != 5:
                raise ValueError(f"Invalid guide format at line {i}")
            x1, y1, x2, y2 = map(int, parts[:4])
            layer = parts[4]
            rects.append({'rect': (x1, y1, x2, y2), 'layer': layer})
            i += 1
        i += 1
        guides[net] = rects
    print(guides)
    return guides

def get_pin_locations(net_name: str, net_obj, pin_locations: Dict[str, List[Rect]], component_map: Dict[str, Any], macro_data: Dict[str, Any]) -> List[Tuple[int, int]]:

    origins = [(p.x, p.y) for p in pin_locations.get(net_name, [])]
    for inst_name, pin_name in net_obj.pins():
        if inst_name == 'PIN':
            continue
        comp = component_map.get(inst_name)
        if not comp:
            continue
        macro = macro_data.get(comp.macro())
        if not macro:
            continue
        for p in macro.pins():
            if p.name() == pin_name:
                pr = p.ports()[0]
                break
        else:
            continue
        layer, rects = next(iter(pr.items()))
        r = rects[0]
        rr = Rect(int(r.ll.x), int(r.ll.y), int(r.ur.x), int(r.ur.y))
        rr.transform(comp.orient(), comp.location(), macro.xdim(), macro.ydim())
        cx = (rr.ll.x + rr.ur.x) // 2
        cy = (rr.ll.y + rr.ur.y) // 2
        origins.append((cx, cy))
    return origins

# Add layers and grid_nodes as parameters
def find_nearest_node(x: int, y: int, guides: List[Dict], net: str, layers: List[str], grid_nodes: Dict[str, Set[Node]]) -> Node:

    # First, organize nodes by quadrants around the target point
    # This helps us search in the most promising areas first
    best_node = None
    best_distance = float('infinity')

    # Check each layer in order of preference (can prioritize certain layers)
    # We'll prefer layers that have guide constraints for this net
    guide_layers = {g['layer'] for g in guides}
    prioritized_layers = [l for l in layers if l in guide_layers] + [l for l in layers if l not in guide_layers]

    # For efficiency, we'll search in expanding "rings" around our target
    search_radius = 100  # Initial search radius - can be tuned for your grid density
    max_radius = 10000   # Maximum search radius before giving up

    while search_radius <= max_radius and best_node is None:
        # Define search box around target point
        x_min, x_max = x - search_radius, x + search_radius
        y_min, y_max = y - search_radius, y + search_radius

        for layer in prioritized_layers:
            # Filter nodes in the current search box
            candidates = []
            for node in grid_nodes[layer]:
                node_layer, node_x, node_y = node
                # Quick boundary check before distance calculation
                if x_min <= node_x <= x_max and y_min <= node_y <= y_max:
                    distance = (node_x - x)*2 + (node_y - y)*2
                    if distance < best_distance:
                        candidates.append((distance, node))

            # Sort candidates by distance and check best ones first
            if candidates:
                candidates.sort()  # Sort by distance (first element of tuple)
                for distance, node in candidates:
                    # If we're in a guide layer, check if the node is within a guide
                    if guides and layer in guide_layers:
                        is_in_guide = any(
                            g['layer'] == layer and
                            g['rect'][0] <= node[1] <= g['rect'][2] and
                            g['rect'][1] <= node[2] <= g['rect'][3]
                            for g in guides
                        )
                        if not is_in_guide:
                            continue

                    # We found a valid node
                    if distance < best_distance:
                        best_distance = distance
                        best_node = node

        # If we haven't found anything, expand the search radius
        if best_node is None:
            search_radius *= 2

    # If we still haven't found anything, fall back to checking all nodes
    if best_node is None:
        all_nodes = [n for L in layers for n in grid_nodes[L]]
        if not all_nodes:
            raise ValueError(f"No grid nodes available for net {net}")
        best_node = min(all_nodes, key=lambda n: (n[1] - x)*2 + (n[2] - y)*2)

    return best_node

def is_within_guide(node: Node, guides: List[Dict]) -> bool:

    layer, x, y = node
    for g in guides:
        if g['layer'] == layer:
            x1, y1, x2, y2 = g['rect']
            if x1 <= x <= x2 and y1 <= y <= y2:
                return True
    return False

def build_path(came_from: Dict[Node, Node], current: Node) -> List[Node]:

    path = [current]
    while current in came_from:
        current = came_from[current]
        path.append(current)
    return path[::-1]

def routing_heuristic(node: Node, goal: Node, layers: List[str]) -> float:

    # Extract coordinates
    current_layer, x1, y1 = node
    goal_layer, x2, y2 = goal

    # Calculate layer indices for both nodes
    layer_indices = {L: i for i, L in enumerate(layers)}
    current_layer_idx = layer_indices[current_layer]
    goal_layer_idx = layer_indices[goal_layer]

    # Define layer-specific properties
    # Lower values for preferred routing directions
    layer_direction_factors = {
        'met1': {'x': 1.5, 'y': 0.8},  # Horizontal preference
        'met2': {'x': 0.8, 'y': 1.5},  # Vertical preference
        'met3': {'x': 1.5, 'y': 0.8},  # Horizontal preference
        'met4': {'x': 0.8, 'y': 1.5},  # Vertical preference
        'met5': {'x': 1.5, 'y': 0.8},  # Horizontal preference
        'li1': {'x': 1.2, 'y': 1.0}    # Slight horizontal preference
    }

    # Layer congestion factors - higher means more congested/expensive
    layer_congestion = {
        'met1': 1.2,  # Often congested being close to devices
        'met2': 1.0,
        'met3': 0.9,
        'met4': 0.8,
        'met5': 0.7,  # Higher layers usually less congested
        'li1': 1.5    # Local interconnect very congested
    }

    # Via transition costs - not uniform between all layers
    via_costs = {
        ('li1', 'met1'): 12,
        ('met1', 'met2'): 8,
        ('met2', 'met3'): 7,
        ('met3', 'met4'): 7,
        ('met4', 'met5'): 6
    }

    # Calculate horizontal and vertical distances
    dx = abs(x2 - x1)
    dy = abs(y2 - y1)

    # Apply directional preferences based on current layer
    direction_factors = layer_direction_factors.get(current_layer, {'x': 1.0, 'y': 1.0})
    weighted_dx = dx * direction_factors['x']
    weighted_dy = dy * direction_factors['y']

    # Use Chebyshev distance (allows diagonal movement) with some Manhattan influence
    # This better handles the fact that diagonal moves on a grid still take time
    distance_cost = max(weighted_dx, weighted_dy) * 0.7 + (weighted_dx + weighted_dy) * 0.3

    # Apply current layer's congestion factor
    distance_cost *= layer_congestion.get(current_layer, 1.0)

    # Calculate layer transition cost
    layer_cost = 0
    if current_layer != goal_layer:
        # Calculate total via cost along the shortest path between layers
        if current_layer_idx < goal_layer_idx:
            # Moving up in layers
            for i in range(current_layer_idx, goal_layer_idx):
                layer_pair = (layers[i], layers[i+1])
                layer_cost += via_costs.get(layer_pair, 10)  # Default cost if not specified
        else:
            # Moving down in layers
            for i in range(goal_layer_idx, current_layer_idx):
                layer_pair = (layers[i], layers[i+1])
                layer_cost += via_costs.get(layer_pair, 10)  # Default cost if not specified

    # Return the combined heuristic value
    return distance_cost + layer_cost

# Add routing_graph and MIN_VIA_SPACING as parameters
def get_valid_neighbors(current: Node, graph: Dict[Node, List[Node]], blocked: Dict[str, Set[Node]], guides: List[Dict], min_via_spacing: int) -> List[Node]:

    neighbors = []
    # Use the passed graph parameter
    for neighbor in graph[current]:
        if neighbor in blocked[neighbor[0]]:
            continue
        if neighbor[0] != current[0]:
            via_loc = (neighbor[1], neighbor[2])
            # Use the passed min_via_spacing parameter
            if "vias" in blocked and any(abs(v[0] - via_loc[0]) + abs(v[1] - via_loc[1]) < min_via_spacing for v in blocked["vias"]):
                 continue
        if guides and not is_within_guide(neighbor, guides):
            continue
        neighbors.append(neighbor)
    return neighbors

# Add layers, routing_graph, and grid_nodes as parameters
def find_route(start: Node, goal: Node, guides: List[Dict], net: str, blocked: Dict[str, Set[Node]], layers: List[str], routing_graph: Dict[Node, List[Node]], grid_nodes: Dict[str, Set[Node]]) -> List[Node]:

    # Use the passed layers parameter
    layer_indices = {L: i for i, L in enumerate(layers)}
    # Pass necessary variables to routing_heuristic
    open_set = [(routing_heuristic(start, goal, layers), start)]
    came_from = {}
    g_score = {start: 0}
    visited = set()

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal:
            return build_path(came_from, current)
        if current in visited:
            continue
        visited.add(current)
        # Pass necessary variables to get_valid_neighbors
        neighbors = get_valid_neighbors(current, routing_graph, blocked, guides, MIN_VIA_SPACING)
        for neighbor in neighbors:
            move_cost = VIA_PENALTY if neighbor[0] != current[0] else 1
            tentative_g = g_score[current] + move_cost
            # Pass necessary variables to routing_heuristic
            if tentative_g < g_score.get(neighbor, float('inf')):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                heapq.heappush(open_set, (tentative_g + routing_heuristic(neighbor, goal, layers), neighbor))

    # Second pass without guides constraint
    open_set = [(routing_heuristic(start, goal, layers), start)]
    came_from = {}
    g_score = {start: 0}
    visited = set()

    while open_set:
        _, current = heapq.heappop(open_set)
        if current == goal:
            return build_path(came_from, current)
        if current in visited:
            continue
        visited.add(current)
        # Pass necessary variables to get_valid_neighbors, with guides set to []
        neighbors = get_valid_neighbors(current, routing_graph, blocked, [], MIN_VIA_SPACING)
        for neighbor in neighbors:
            move_cost = VIA_PENALTY if neighbor[0] != current[0] else 1
            tentative_g = g_score[current] + move_cost
            # Pass necessary variables to routing_heuristic
            if tentative_g < g_score.get(neighbor, float('inf')):
                came_from[neighbor] = current
                g_score[neighbor] = tentative_g
                heapq.heappush(open_set, (tentative_g + routing_heuristic(neighbor, goal, layers), neighbor))

    return []

def add_route_to_net(path: List[Node], net_obj) -> None:

    if not path:
        return
    current_layer = path[0][0]
    # Use the actual coordinates from the node
    current_x = path[0][1]
    current_y = path[0][2]
    previous_x = current_x
    previous_y = current_y
    for node in path[1:]:
        layer = node[0]
        x = node[1]
        y = node[2]
        if layer != current_layer:
            # Add the segment for the previous layer
            net_obj.addRect(current_layer, min(previous_x, current_x), min(previous_y, current_y), max(previous_x, current_x), max(previous_y, current_y))
            current_layer = layer
            previous_x = x
            previous_y = y
        else:
            previous_x = x
            previous_y = y
    # Add the final segment
    net_obj.addRect(current_layer, min(previous_x, current_x), min(previous_y, current_y), max(previous_x, current_x), max(previous_y, current_y))


detailed_route('/content/c432.def', '/content/sky130.lef', '/content/c432.guide', '/content/c432_out.def')