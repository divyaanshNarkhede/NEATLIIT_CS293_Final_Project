import json
import random
import math
import os

# ================= CONFIGURATION =================
NUM_NODES = 50000          # Number of nodes
AVG_DEGREE = 4             # Average edges per node (Road networks usually ~3-4)
NUM_QUERIES = 100          # Total query events
APPROX_BATCH_SIZE = 10     # Number of sub-queries inside one approx_shortest_path event

# Ensure output directory exists
OUTPUT_DIR = "./inputs"
if not os.path.exists(OUTPUT_DIR):
    os.makedirs(OUTPUT_DIR)

OUTPUT_GRAPH_FILE = os.path.join(OUTPUT_DIR, "graph.json")
OUTPUT_QUERY_FILE = os.path.join(OUTPUT_DIR, "queries.json")

# Constants for Mumbai-like coordinates (from your sample)
BASE_LAT = 19.0760
BASE_LON = 72.8777
AREA_SPREAD = 0.2  # Degrees (~20km spread)

POI_TYPES = ["restaurant", "hospital", "pharmacy", "hotel", "petrol station", "atm"]
ROAD_TYPES = ["primary", "secondary", "tertiary", "local", "expressway"]

# ================= HELPER FUNCTIONS =================

def calculate_distance(lat1, lon1, lat2, lon2):
    # Approximate Euclidean distance for local areas (sufficient for graph generation)
    # 1 degree lat ~ 111km. 
    dlat = (lat2 - lat1) * 111000
    dlon = (lon2 - lon1) * 111000 * math.cos(math.radians((lat1 + lat2) / 2))
    return math.sqrt(dlat*dlat + dlon*dlon)

def generate_nodes(n):
    nodes = []
    print(f"Generating {n} nodes...")
    for i in range(n):
        lat = BASE_LAT + random.uniform(-AREA_SPREAD, AREA_SPREAD)
        lon = BASE_LON + random.uniform(-AREA_SPREAD, AREA_SPREAD)
        
        # Randomly assign POIs
        node_pois = []
        if random.random() < 0.3: # 30% chance a node has POIs
            k = random.randint(1, 2)
            node_pois = random.sample(POI_TYPES, k)
            
        nodes.append({
            "id": i,
            "lat": lat,
            "lon": lon,
            "pois": node_pois
        })
    return nodes

def generate_edges(nodes, avg_degree):
    edges = []
    edge_id_counter = 0
    n = len(nodes)
    
    print(f"Generating edges (Targeting ~{n * avg_degree} edges)...")
    
    # Optimization: To avoid O(N^2) distance checks, sort by Latitude 
    # and only check a window of neighbors.
    sorted_nodes = sorted(nodes, key=lambda x: x["lat"])
    
    window_size = int(math.sqrt(n)) * 2 # Heuristic window size
    
    for i in range(n):
        u = sorted_nodes[i]
        
        # Look at a window of nodes around the current one in the sorted list
        start_idx = max(0, i - window_size)
        end_idx = min(n, i + window_size)
        
        candidates = []
        for j in range(start_idx, end_idx):
            if i == j: continue
            v = sorted_nodes[j]
            
            # Quick longitude check to filter obviously far nodes
            if abs(u["lon"] - v["lon"]) > (AREA_SPREAD / 10): 
                continue
                
            dist = calculate_distance(u["lat"], u["lon"], v["lat"], v["lon"])
            candidates.append((dist, v["id"]))
            
        # Connect to the closest 'degree' neighbors
        candidates.sort() # Sort by distance
        
        # Randomize degree slightly to make it organic (2 to 6 edges)
        degree = random.randint(2, 6)
        
        for k in range(min(len(candidates), degree)):
            dist, v_id = candidates[k]
            
            # Add some randomness to speed
            road_type = random.choice(ROAD_TYPES)
            base_speed = {
                "expressway": 100, "primary": 60, "secondary": 40, 
                "tertiary": 30, "local": 20
            }[road_type]
            
            speed = base_speed * random.uniform(0.8, 1.2) # km/h
            speed_mps = speed * (5/18)
            
            avg_time = dist / speed_mps
            
            edges.append({
                "id": edge_id_counter,
                "u": u["id"],
                "v": v_id,
                "length": round(dist, 2),
                "average_time": round(avg_time, 2),
                "oneway": random.choice([True, False]),
                "road_type": road_type
            })
            edge_id_counter += 1
            
    print(f"Generated {len(edges)} edges.")
    return edges

def generate_queries(num_queries, num_nodes):
    queries = []
    print(f"Generating {num_queries} queries...")
    
    event_types = ["k_shortest_paths", "k_shortest_paths_heuristic", "approx_shortest_path"]
    
    for i in range(num_queries):
        q_type = random.choice(event_types)
        
        if q_type == "approx_shortest_path":
            # Batch query
            sub_queries = []
            for _ in range(APPROX_BATCH_SIZE):
                s = random.randint(0, num_nodes - 1)
                t = random.randint(0, num_nodes - 1)
                while s == t: t = random.randint(0, num_nodes - 1)
                sub_queries.append({"source": s, "target": t})
            
            queries.append({
                "type": "approx_shortest_path",
                "id": i,
                "queries": sub_queries,
                "time_budget_ms": 100, # Generous budget for large graphs
                "acceptable_error_pct": 15.0
            })
            
        elif q_type == "k_shortest_paths_heuristic":
            s = random.randint(0, num_nodes - 1)
            t = random.randint(0, num_nodes - 1)
            while s == t: t = random.randint(0, num_nodes - 1)
            
            queries.append({
                "type": "k_shortest_paths_heuristic",
                "id": i,
                "source": s,
                "target": t,
                "k": random.randint(3, 10),
                "overlap_threshold": random.choice([40, 50, 60, 70])
            })
            
        else: # k_shortest_paths
            s = random.randint(0, num_nodes - 1)
            t = random.randint(0, num_nodes - 1)
            while s == t: t = random.randint(0, num_nodes - 1)
            
            queries.append({
                "type": "k_shortest_paths",
                "id": i,
                "source": s,
                "target": t,
                "k": random.randint(3, 10),
                "mode": "distance"
            })
            
    return queries

# ================= MAIN EXECUTION =================

def main():
    # 1. Generate Graph
    nodes = generate_nodes(NUM_NODES)
    edges = generate_edges(nodes, AVG_DEGREE)
    
    graph_data = {
        "meta": {
            "id": f"large_graph_{NUM_NODES}_nodes",
            "nodes": NUM_NODES,
            "description": "Auto-generated large scale test graph"
        },
        "nodes": nodes,
        "edges": edges
    }
    
    with open(OUTPUT_GRAPH_FILE, 'w', encoding='utf-8') as f:
        json.dump(graph_data, f, indent=2)
    print(f"Graph saved to {OUTPUT_GRAPH_FILE}")

    # 2. Generate Queries
    events = generate_queries(NUM_QUERIES, NUM_NODES)
    
    query_data = {
        "meta": {
            "id": f"large_queries_{NUM_QUERIES}"
        },
        "events": events
    }
    
    with open(OUTPUT_QUERY_FILE, 'w', encoding='utf-8') as f:
        json.dump(query_data, f, indent=2)
    print(f"Queries saved to {OUTPUT_QUERY_FILE}")

if __name__ == "__main__":
    main()