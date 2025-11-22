import json
import random
import math
import os

# ================= CONFIGURATION =================
NUM_NODES = 5000           # Number of nodes
NUM_ORDERS = 500           # Number of delivery orders  
NUM_DRIVERS = 10           # Number of delivery drivers
DEPOT_NODE = 0             # Central depot node ID

# Constants for Mumbai-like coordinates
BASE_LAT = 19.0760
BASE_LON = 72.8777
AREA_SPREAD = 0.2  # Degrees (~20km spread)

POI_TYPES = ["restaurant", "hospital", "pharmacy", "hotel", "supermarket", "office", "school", "mall"]
ROAD_TYPES = ["primary", "secondary", "tertiary", "local", "expressway"]

# ================= HELPER FUNCTIONS =================

def calculate_distance(lat1, lon1, lat2, lon2):
    """Calculate approximate Euclidean distance in meters"""
    dlat = (lat2 - lat1) * 111000
    dlon = (lon2 - lon1) * 111000 * math.cos(math.radians((lat1 + lat2) / 2))
    return math.sqrt(dlat*dlat + dlon*dlon)

def generate_nodes(n):
    """Generate nodes with realistic POI distribution for delivery scenarios"""
    nodes = []
    print(f"Generating {n} nodes...")
    
    restaurant_nodes = set()
    residential_nodes = set()
    
    for i in range(n):
        lat = BASE_LAT + random.uniform(-AREA_SPREAD, AREA_SPREAD)
        lon = BASE_LON + random.uniform(-AREA_SPREAD, AREA_SPREAD)
        
        node_pois = []
        
        # Assign POIs: 10% restaurants, 30% residential, 15% other POIs
        rand_val = random.random()
        if rand_val < 0.1:
            node_pois = ["restaurant"]
            restaurant_nodes.add(i)
        elif rand_val < 0.4:
            node_pois = ["residential"]
            residential_nodes.add(i)
        elif random.random() < 0.15:
            k = random.randint(1, 2)
            available_pois = [p for p in POI_TYPES if p not in ["restaurant", "residential"]]
            node_pois = random.sample(available_pois, k)
            
        nodes.append({
            "id": i,
            "lat": round(lat, 6),
            "lon": round(lon, 6),
            "pois": node_pois
        })
    
    print(f"  - {len(restaurant_nodes)} restaurant nodes")
    print(f"  - {len(residential_nodes)} residential nodes")
    return nodes, restaurant_nodes, residential_nodes

def generate_edges(nodes):
    """Generate realistic road network edges"""
    edges = []
    edge_id_counter = 0
    n = len(nodes)
    avg_degree = 3.5
    
    print(f"Generating edges (Targeting ~{n * avg_degree} edges)...")
    
    # Use spatial partitioning for efficient neighbor finding
    sorted_nodes = sorted(nodes, key=lambda x: x["lat"])
    window_size = int(math.sqrt(n)) * 2
    
    # Create minimum spanning tree for connectivity
    print("  Building minimum spanning tree for connectivity...")
    connected = set([0])
    unconnected = set(range(1, n))
    
    while unconnected:
        u = random.choice(list(connected))
        v = random.choice(list(unconnected))
        
        dist = calculate_distance(nodes[u]["lat"], nodes[u]["lon"], 
                                 nodes[v]["lat"], nodes[v]["lon"])
        
        if dist < 5000:  # Only connect reasonably close nodes
            road_type = "secondary" if random.random() < 0.7 else "primary"
            base_speed = {
                "expressway": 100, "primary": 60, "secondary": 40, 
                "tertiary": 30, "local": 20
            }[road_type]
            
            speed = base_speed * random.uniform(0.8, 1.2)
            speed_mps = speed * (5/18)
            avg_time = dist / speed_mps
            
            # Generate speed profile (96 slots = 24 hours in 15-min intervals)
            speed_profile = []
            for hour in range(24):
                for quarter in range(4):
                    # Simulate traffic patterns
                    hour_factor = 1.0
                    if (7 <= hour <= 9) or (16 <= hour <= 18):  # Rush hours
                        hour_factor = 0.5 + random.uniform(0.2, 0.4)
                    else:
                        hour_factor = 0.8 + random.uniform(0.1, 0.3)
                    
                    slot_speed = speed * hour_factor
                    speed_profile.append(round(slot_speed, 1))
            
            edges.append({
                "id": edge_id_counter,
                "u": u,
                "v": v,
                "length": round(dist, 2),
                "average_time": round(avg_time, 2),
                "speed_profile": speed_profile,
                "oneway": random.random() < 0.1,
                "road_type": road_type
            })
            edge_id_counter += 1
            
            connected.add(v)
            unconnected.remove(v)
    
    # Add additional edges for network density
    print("  Adding additional edges for network density...")
    target_edges = int(n * avg_degree)
    
    for i in range(n):
        if len(edges) >= target_edges:
            break
            
        u = i
        start_idx = max(0, i - window_size)
        end_idx = min(n, i + window_size)
        
        candidates = []
        for j in range(start_idx, end_idx):
            if i == j: 
                continue
            v = sorted_nodes[j]["id"]
            
            # Check if edge already exists
            edge_exists = any((e["u"] == u and e["v"] == v) or 
                             (e["v"] == u and e["u"] == v) for e in edges)
            if edge_exists:
                continue
                
            dist = calculate_distance(nodes[u]["lat"], nodes[u]["lon"],
                                     nodes[v]["lat"], nodes[v]["lon"])
            
            if dist < 3000:
                candidates.append((dist, v))
        
        # Connect to closest candidates
        candidates.sort()
        for dist, v in candidates[:3]:  # Connect to up to 3 closest neighbors
            road_type = random.choice(ROAD_TYPES)
            base_speed = {
                "expressway": 100, "primary": 60, "secondary": 40, 
                "tertiary": 30, "local": 20
            }[road_type]
            
            speed = base_speed * random.uniform(0.8, 1.2)
            speed_mps = speed * (5/18)
            avg_time = dist / speed_mps
            
            # Generate speed profile
            speed_profile = []
            for hour in range(24):
                for quarter in range(4):
                    hour_factor = 1.0
                    if (7 <= hour <= 9) or (16 <= hour <= 18):
                        hour_factor = 0.5 + random.uniform(0.2, 0.4)
                    else:
                        hour_factor = 0.8 + random.uniform(0.1, 0.3)
                    
                    slot_speed = speed * hour_factor
                    speed_profile.append(round(slot_speed, 1))
            
            edges.append({
                "id": edge_id_counter,
                "u": u,
                "v": v,
                "length": round(dist, 2),
                "average_time": round(avg_time, 2),
                "speed_profile": speed_profile,
                "oneway": random.random() < 0.15,
                "road_type": road_type
            })
            edge_id_counter += 1
            
            if len(edges) >= target_edges:
                break
    
    print(f"Generated {len(edges)} edges.")
    return edges

def generate_delivery_queries(num_orders, num_drivers, num_nodes, restaurant_nodes, residential_nodes, depot_node=0):
    """Generate realistic delivery orders for food delivery scenario"""
    print(f"Generating {num_orders} delivery orders with {num_drivers} drivers...")
    
    # Convert sets to lists for random sampling
    restaurant_list = list(restaurant_nodes)
    residential_list = list(residential_nodes)
    
    # Ensure we have enough restaurants and residential nodes
    if len(restaurant_list) < num_orders // 10:
        restaurant_list = list(range(min(100, num_nodes)))
    
    if len(residential_list) < num_orders:
        residential_list = list(range(num_nodes))
    
    orders = []
    for order_id in range(num_orders):
        # Pickup from restaurant
        pickup = random.choice(restaurant_list)
        
        # Delivery to residential location
        dropoff = random.choice(residential_list)
        while dropoff == pickup:  # Ensure different nodes
            dropoff = random.choice(residential_list)
        
        orders.append({
            "order_id": order_id,
            "pickup": pickup,
            "dropoff": dropoff
        })
    
    # Create fleet configuration
    fleet = {
        "num_delievery_guys": num_drivers,  # Note: typo to match project spec
        "depot_node": depot_node
    }
    
    query_data = {
        "orders": orders,
        "fleet": fleet
    }
    
    print(f"  - Orders: {len(orders)}")
    print(f"  - Drivers: {num_drivers}")
    print(f"  - Depot node: {depot_node}")
    
    return query_data

# ================= MAIN EXECUTION =================

def main():
    # Create output directory
    output_dir = "./inputs"
    if not os.path.exists(output_dir):
        os.makedirs(output_dir)
    
    output_graph_file = os.path.join(output_dir, "graph.json")
    output_query_file = os.path.join(output_dir, "queries.json")
    
    print("=== Phase 3 Test Case Generator ===")
    
    # Generate graph
    nodes, restaurants, residentials = generate_nodes(NUM_NODES)
    edges = generate_edges(nodes)
    
    graph_data = {
        "meta": {
            "id": "phase3_testcase",
            "nodes": len(nodes),
            "description": "Test case for Phase 3 delivery scheduling"
        },
        "nodes": nodes,
        "edges": edges
    }
    
    # Generate queries
    query_data = generate_delivery_queries(NUM_ORDERS, NUM_DRIVERS, len(nodes), restaurants, residentials)
    
    # Write files
    with open(output_graph_file, 'w', encoding='utf-8') as f:
        json.dump(graph_data, f, indent=2)
    print(f"Graph saved to {output_graph_file}")
    
    with open(output_query_file, 'w', encoding='utf-8') as f:
        json.dump(query_data, f, indent=2)
    print(f"Queries saved to {output_query_file}")
    
    # Print summary
    print("\n=== GENERATION SUMMARY ===")
    print(f"Graph: {len(graph_data['nodes'])} nodes, {len(graph_data['edges'])} edges")
    print(f"Orders: {len(query_data['orders'])}")
    print(f"Drivers: {query_data['fleet']['num_delievery_guys']}")
    print(f"Depot: Node {query_data['fleet']['depot_node']}")

if __name__ == "__main__":
    main()