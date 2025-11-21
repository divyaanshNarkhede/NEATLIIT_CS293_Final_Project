import os
import json
import random
import math
import heapq

# ==========================================
# CONFIGURATION & SETUP
# ==========================================
INPUT_DIR = "inputs"
OUTPUT_DIR = "outputs"

# Create directories if they don't exist
os.makedirs(INPUT_DIR, exist_ok=True)
os.makedirs(OUTPUT_DIR, exist_ok=True)

GRAPH_FILE = os.path.join(INPUT_DIR, "graph.json")
QUERY_FILE = os.path.join(INPUT_DIR, "queries.json")
OUTPUT_FILE = os.path.join(OUTPUT_DIR, "expected_phase1_output.json")

# Generation Parameters
NUM_NODES = 10000
NUM_EDGES = 40000
NUM_QUERIES = 50
BASE_LAT = 19.07
BASE_LON = 72.87
COORD_SPREAD = 0.05

ROAD_TYPES = ["primary", "secondary", "tertiary", "local", "expressway"]
POIS = ["restaurant", "petrol station", "hospital", "pharmacy", "hotel", "atm"]

# ==========================================
# PART 1: GENERATOR
# ==========================================

def dist_euclidean_gen(n1, n2):
    # Approx meters for generation
    dy = (n1['lat'] - n2['lat']) * 111000
    dx = (n1['lon'] - n2['lon']) * 111000 * math.cos(math.radians(BASE_LAT))
    return math.sqrt(dx*dx + dy*dy)

def generate_speed_profile(base_speed):
    # Generate 96 slots (15 min intervals) representing 24 hours
    # Speeds are in m/s
    profile = []
    for i in range(96):
        hour = (i * 15) / 60
        speed_factor = 1.0
        
        # Morning Peak (8 AM - 11 AM) -> Slower
        if 8 <= hour <= 11:
            speed_factor = random.uniform(0.4, 0.7)
        # Evening Peak (5 PM - 8 PM) -> Slower
        elif 17 <= hour <= 20:
            speed_factor = random.uniform(0.4, 0.7)
        # Late Night (11 PM - 5 AM) -> Faster
        elif hour >= 23 or hour <= 5:
            speed_factor = random.uniform(1.1, 1.3)
        
        current_speed = base_speed * speed_factor
        # Clamp speed reasonable bounds (e.g., min 2 m/s)
        current_speed = max(2.0, current_speed)
        profile.append(round(current_speed, 1))
    return profile

def generate_graph():
    print(f"[Generator] Creating Graph with {NUM_NODES} nodes and {NUM_EDGES} edges...")
    nodes = []
    for i in range(NUM_NODES):
        node_pois = []
        if random.random() < 0.3: 
            k = random.randint(1, 2)
            node_pois = random.sample(POIS, k)

        nodes.append({
            "id": i,
            "lat": round(BASE_LAT + random.uniform(-COORD_SPREAD, COORD_SPREAD), 6),
            "lon": round(BASE_LON + random.uniform(-COORD_SPREAD, COORD_SPREAD), 6),
            "pois": node_pois
        })

    edges = []
    existing_edges = set()
    edge_id_counter = 10000
    
    count = 0
    while count < NUM_EDGES:
        u = random.randint(0, NUM_NODES - 1)
        v = random.randint(0, NUM_NODES - 1)
        
        if u == v: continue
        if (u, v) in existing_edges: continue
        
        existing_edges.add((u, v))
        
        length = dist_euclidean_gen(nodes[u], nodes[v])
        # Base speed in m/s (approx 20 to 80 km/h)
        base_speed_mps = random.uniform(5.5, 22.2) 
        avg_time = length / base_speed_mps
        
        # Generate dynamic speed profile
        speed_prof = generate_speed_profile(base_speed_mps)

        edges.append({
            "id": edge_id_counter,
            "u": u,
            "v": v,
            "length": round(length, 2),
            "average_time": round(avg_time, 2),
            "speed_profile": speed_prof,
            "oneway": random.choice([True, False]),
            "road_type": random.choice(ROAD_TYPES)
        })
        edge_id_counter += 1
        count += 1

    graph_data = {
        "meta": {
            "id": "phase1_test",
            "nodes": NUM_NODES,
            "description": "Generated Test Case with Speed Profiles"
        },
        "nodes": nodes,
        "edges": edges
    }

    with open(GRAPH_FILE, 'w') as f:
        json.dump(graph_data, f, indent=2)
    print(f"[Generator] Graph saved to {GRAPH_FILE}")
    return nodes, edges

def generate_queries(nodes, edges):
    print(f"[Generator] Generating {NUM_QUERIES} queries...")
    events = []
    node_ids = [n['id'] for n in nodes]
    edge_ids = [e['id'] for e in edges]

    for i in range(1, NUM_QUERIES + 1):
        q_type = random.choices(
            ["shortest_path", "knn", "update"], 
            weights=[0.6, 0.2, 0.2]
        )[0]

        if q_type == "shortest_path":
            src = random.choice(node_ids)
            tgt = random.choice(node_ids)
            while src == tgt: tgt = random.choice(node_ids)
            
            constraints = {}
            # Randomly add constraints
            if random.random() < 0.2:
                constraints["forbidden_nodes"] = random.sample(node_ids, min(3, len(node_ids)))
            if random.random() < 0.2:
                constraints["forbidden_road_types"] = [random.choice(ROAD_TYPES)]

            q = {
                "type": "shortest_path",
                "id": i,
                "source": src,
                "target": tgt,
                "mode": random.choice(["time", "distance"]),
            }
            if constraints: q["constraints"] = constraints
            events.append(q)

        elif q_type == "knn":
            metric = random.choice(["shortest_path", "euclidean"])
            
            q = {
                "type": "knn",
                "id": i,
                "poi": random.choice(POIS),
                "query_point": {
                    "lat": round(BASE_LAT + random.uniform(-COORD_SPREAD, COORD_SPREAD), 6),
                    "lon": round(BASE_LON + random.uniform(-COORD_SPREAD, COORD_SPREAD), 6)
                },
                "k": random.randint(1, 5),
                "metric": metric
            }
            events.append(q)

        elif q_type == "update":
            update_type = random.choice(["remove_edge", "modify_edge"])
            target_edge = random.choice(edge_ids)
            
            if update_type == "remove_edge":
                events.append({"type": "remove_edge", "id": i, "edge_id": target_edge})
            else:
                events.append({
                    "type": "modify_edge",
                    "id": i,
                    "edge_id": target_edge,
                    "patch": {
                        "length": round(random.uniform(50, 500), 2),
                        "average_time": round(random.uniform(5, 60), 2)
                        # Note: Not patching speed_profile here to keep simple, 
                        # but patch can theoretically include it.
                    }
                })

    query_data = {
        "meta": { "id": "qset_phase1" },
        "events": events
    }

    with open(QUERY_FILE, 'w') as f:
        json.dump(query_data, f, indent=2)
    print(f"[Generator] Queries saved to {QUERY_FILE}")

# ==========================================
# PART 2: SOLVER (EXPECTED OUTPUT)
# ==========================================

class GraphSolver:
    def __init__(self, graph_file):
        with open(graph_file, 'r') as f:
            data = json.load(f)
        
        self.nodes = {n['id']: n for n in data['nodes']}
        self.adj = {n['id']: [] for n in data['nodes']}
        self.edges = {} # ID -> Edge Data

        for e in data['edges']:
            self.edges[e['id']] = e
            self.add_adj(e)

    def add_adj(self, edge):
        # Store (neighbor, edge_id)
        self.adj[edge['u']].append((edge['v'], edge['id']))
        if not edge['oneway']:
            self.adj[edge['v']].append((edge['u'], edge['id']))

    def calculate_dynamic_traversal_time(self, edge, start_time):
        """
        Calculates time taken to cross an edge starting at start_time (seconds),
        accounting for the 96-slot speed profile and overflow into next slots.
        """
        length_remaining = edge['length']
        current_time = start_time
        time_taken = 0.0

        while length_remaining > 0:
            # 15 minute slots = 900 seconds
            slot_index = int((current_time // 900) % 96)
            
            # Get speed in current slot
            speed = edge['speed_profile'][slot_index]
            if speed <= 0.001: speed = 0.1 # Prevent div by zero
            
            # Time remaining in this specific 15-min slot
            time_in_slot = 900 - (current_time % 900)
            
            distance_possible_in_slot = speed * time_in_slot
            
            if length_remaining <= distance_possible_in_slot:
                # We can finish the edge in this slot
                dt = length_remaining / speed
                time_taken += dt
                length_remaining = 0
            else:
                # We consume the rest of this slot and continue to next
                length_remaining -= distance_possible_in_slot
                time_taken += time_in_slot
                current_time += time_in_slot
        
        return time_taken

    def get_edge_weight(self, edge_id, mode, current_elapsed_time):
        e = self.edges[edge_id]
        
        if mode == "distance":
            return e['length']
        
        elif mode == "time":
            # If speed profile exists, calculate dynamic time
            if 'speed_profile' in e and e['speed_profile']:
                return self.calculate_dynamic_traversal_time(e, current_elapsed_time)
            else:
                return e['average_time']
        
        return float('inf')

def dist_euclidean_solver(lat1, lon1, lat2, lon2):
    dy = (lat1 - lat2) * 111000
    dx = (lon1 - lon2) * 111000 * math.cos(math.radians((lat1 + lat2) / 2))
    return math.sqrt(dx*dx + dy*dy)

def solve_dijkstra(graph, src, tgt, mode, constraints):
    forbidden_nodes = set(constraints.get("forbidden_nodes", []))
    forbidden_roads = set(constraints.get("forbidden_road_types", []))
    
    if src in forbidden_nodes or tgt in forbidden_nodes:
        return None, float('inf')

    # Priority Queue stores: (cost, u)
    # cost is distance in meters OR time in seconds
    pq = [(0.0, src)]
    
    min_cost = {node: float('inf') for node in graph.nodes}
    parent = {node: None for node in graph.nodes}
    min_cost[src] = 0.0

    while pq:
        d, u = heapq.heappop(pq)

        if d > min_cost[u]: continue
        if u == tgt: break

        for v, eid in graph.adj[u]:
            edge = graph.edges[eid]
            
            # Constraints check
            if v in forbidden_nodes: continue
            if edge['road_type'] in forbidden_roads: continue
            if edge.get('removed', False): continue

            # Calculate weight
            # For time mode, we pass 'd' (current elapsed time) to handle speed profiles
            weight = graph.get_edge_weight(eid, mode, d)
            
            new_cost = d + weight
            
            if new_cost < min_cost[v]:
                min_cost[v] = new_cost
                parent[v] = u
                heapq.heappush(pq, (new_cost, v))

    if min_cost[tgt] == float('inf'):
        return None, float('inf')

    # Reconstruct path
    path = []
    curr = tgt
    while curr is not None:
        path.append(curr)
        curr = parent[curr]
    path.reverse()
    
    return path, min_cost[tgt]

def solve_knn(graph, query, id):
    k = query['k']
    lat = query['query_point']['lat']
    lon = query['query_point']['lon']
    target_poi = query['poi']
    metric = query.get('metric', 'euclidean') 

    candidates = []
    for nid, node in graph.nodes.items():
        if target_poi in node.get('pois', []):
            candidates.append(nid)
            
    if not candidates:
        return {"id": id, "nodes": []}

    results = []

    if metric == "euclidean":
        for nid in candidates:
            n = graph.nodes[nid]
            d = dist_euclidean_solver(lat, lon, n['lat'], n['lon'])
            results.append((d, nid))
        results.sort()
        
    elif metric == "shortest_path":
        # 1. Find physically nearest node to start search
        nearest_node = None
        min_dist = float('inf')
        for nid, n in graph.nodes.items():
            d = dist_euclidean_solver(lat, lon, n['lat'], n['lon'])
            if d < min_dist:
                min_dist = d
                nearest_node = nid
        
        # 2. Run One-to-All Dijkstra (Distance mode)
        pq = [(0, nearest_node)]
        dists = {node: float('inf') for node in graph.nodes}
        dists[nearest_node] = 0
        
        while pq:
            d, u = heapq.heappop(pq)
            if d > dists[u]: continue
            
            for v, eid in graph.adj[u]:
                edge = graph.edges[eid]
                if edge.get('removed', False): continue
                w = graph.get_edge_weight(eid, "distance", 0) # Static distance
                if dists[u] + w < dists[v]:
                    dists[v] = dists[u] + w
                    heapq.heappush(pq, (dists[v], v))
        
        for cand in candidates:
            d = dists.get(cand, float('inf'))
            if d != float('inf'):
                results.append((d, cand))
        results.sort()

    # Extract top K
    top_k_ids = [r[1] for r in results[:k]]
    return {"id": id, "nodes": top_k_ids}

def run_solver():
    print("[Solver] Loading Graph and Queries...")
    G = GraphSolver(GRAPH_FILE)
    
    with open(QUERY_FILE, 'r') as f:
        q_data = json.load(f)

    outputs = []
    
    print("[Solver] Processing events...")
    for event in q_data['events']:
        eid = event['id']
        etype = event['type']

        if etype == "shortest_path":
            path, length = solve_dijkstra(
                G, 
                event['source'], 
                event['target'], 
                event['mode'], 
                event.get('constraints', {})
            )
            
            if path:
                label = "minimum_time" if event['mode'] == "time" else "minimum_distance"
                res = {
                    "id": eid,
                    "possible": True,
                    label: round(length, 3),
                    "path": path
                }
            else:
                res = {"id": eid, "possible": False}
            outputs.append(res)

        elif etype == "knn":
            res = solve_knn(G, event, eid)
            outputs.append(res)

        elif etype == "remove_edge":
            edge_id = event['edge_id']
            done = False
            if edge_id in G.edges:
                if not G.edges[edge_id].get('removed', False):
                    G.edges[edge_id]['removed'] = True
                    done = True
            outputs.append({"id": eid, "done": done})

        elif etype == "modify_edge":
            edge_id = event['edge_id']
            done = False
            if edge_id in G.edges:
                if not G.edges[edge_id].get('removed', False):
                    patch = event.get('patch', {})
                    if 'length' in patch:
                        G.edges[edge_id]['length'] = patch['length']
                    if 'average_time' in patch:
                        G.edges[edge_id]['average_time'] = patch['average_time']
                    if 'road_type' in patch:
                        G.edges[edge_id]['road_type'] = patch['road_type']
                    done = True
            outputs.append({"id": eid, "done": done})

    final_output = {
        "meta": q_data['meta'],
        "results": outputs
    }

    with open(OUTPUT_FILE, 'w') as f:
        json.dump(final_output, f, indent=2)
    print(f"[Solver] Expected outputs saved to {OUTPUT_FILE}")

# ==========================================
# MAIN EXECUTION
# ==========================================
if __name__ == "__main__":
    # 1. Generate Input Data
    nodes, edges = generate_graph()
    generate_queries(nodes, edges)
    
    # 2. Solve and Generate Expected Output
    run_solver()
    
    print("\n[Success] All tasks completed.")
    print(f"1. Graph:   {GRAPH_FILE}")
    print(f"2. Queries: {QUERY_FILE}")
    print(f"3. Output:  {OUTPUT_FILE}")
