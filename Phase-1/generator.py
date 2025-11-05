import json
import time
import os
import networkx as nx

# ---------------------------
# File paths
# ---------------------------
INPUT_DIR = "inputs"
OUTPUT_DIR = "outputs"

GRAPH_FILE = os.path.join(INPUT_DIR, "graph.json")
QUERY_FILE = os.path.join(INPUT_DIR, "queries.json")
OUTPUT_FILE = os.path.join(OUTPUT_DIR, "expected_phase1_output.json")

# Ensure output directory exists
os.makedirs(OUTPUT_DIR, exist_ok=True)

# ---------------------------
# Load graph and queries
# ---------------------------
with open(GRAPH_FILE, "r") as f:
    graph_data = json.load(f)

with open(QUERY_FILE, "r") as f:
    query_data = json.load(f)

# ---------------------------
# Build NetworkX Graph
# ---------------------------
G = nx.DiGraph()

for edge in graph_data["edges"]:
    u = edge["u"]
    v = edge["v"]
    length = edge["length"]
    avg_time = edge.get("average_time", length / 10.0)

    G.add_edge(
        u, v,
        id=edge["id"],
        length=length,
        average_time=avg_time,
        road_type=edge.get("road_type", "unknown"),
        speed_profile=edge.get("speed_profile", [])
    )
    if not edge["oneway"]:
        G.add_edge(
            v, u,
            id=edge["id"],
            length=length,
            average_time=avg_time,
            road_type=edge.get("road_type", "unknown"),
            speed_profile=edge.get("speed_profile", [])
        )

# ---------------------------
# Helper: dynamic travel time
# ---------------------------
def travel_time(edge_data, start_time_s=0.0):
    if not edge_data.get("speed_profile"):
        return edge_data.get("average_time", 0.0)

    speeds = edge_data["speed_profile"]
    slot_duration = 900.0  # 15 min
    dist_left = edge_data["length"]
    curr_time = start_time_s
    total_time = 0.0

    while dist_left > 1e-6:
        slot = int((curr_time % (96 * slot_duration)) / slot_duration)
        curr_speed = max(speeds[slot], 1e-6)
        # time remaining in this slot
        time_in_slot = slot_duration - (curr_time % slot_duration)
        dist_can_travel = curr_speed * time_in_slot

        if dist_left <= dist_can_travel:
            total_time += dist_left / curr_speed
            break
        else:
            dist_left -= dist_can_travel
            curr_time += time_in_slot
            total_time += time_in_slot

    return total_time


# ---------------------------
# Shortest Path Query (time-correct)
# ---------------------------
def shortest_path_query(G, q):
    src = q["source"]
    dst = q["target"]
    mode = q.get("mode", "distance")

    constraints = q.get("constraints", {})
    forbidden_nodes = set(constraints.get("forbidden_nodes", []))
    forbidden_roads = set(constraints.get("forbidden_road_types", []))

    H = nx.DiGraph()
    for u, v, data in G.edges(data=True):
        if u in forbidden_nodes or v in forbidden_nodes:
            continue
        if data.get("road_type") in forbidden_roads:
            continue

        weight = travel_time(data, 0.0) if mode == "time" else data.get("length", 1.0)
        H.add_edge(u, v, **data, weight=weight)

    try:
        path = nx.shortest_path(H, src, dst, weight="weight")
        total_weight = sum(H[path[i]][path[i + 1]]["weight"] for i in range(len(path) - 1))
        result = {
            "id": q["id"],
            "possible": True,
            "path": path,
            f"minimum_{mode}": round(total_weight, 3)
        }
    except nx.NetworkXNoPath:
        result = {"id": q["id"], "possible": False}
    except nx.NodeNotFound:
        result = {"id": q["id"], "possible": False, "error": "Invalid node(s)"}

    return result

# ---------------------------
# KNN Query
# ---------------------------
def knn_query(G, q):
    poi_name = q["poi"]
    k = q["k"]
    metric = q.get("metric", "euclidean")
    q_lat = q["query_point"]["lat"]
    q_lon = q["query_point"]["lon"]

    node_positions = {n["id"]: (n["lat"], n["lon"]) for n in graph_data["nodes"]}
    poi_nodes = [n["id"] for n in graph_data["nodes"] if poi_name in n.get("pois", [])]

    def euclidean(a, b):
        return ((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2) ** 0.5

    results = []
    if metric == "euclidean":
        for nid in poi_nodes:
            lat, lon = node_positions[nid]
            dist = euclidean((lat, lon), (q_lat, q_lon))
            results.append((dist, nid))
    else:
        # shortest-path metric
        nearest = min(node_positions, key=lambda nid: euclidean((q_lat, q_lon), node_positions[nid]))
        for nid in poi_nodes:
            try:
                dist = nx.shortest_path_length(G, nearest, nid, weight="length")
                results.append((dist, nid))
            except nx.NetworkXNoPath:
                continue

    results.sort()
    nearest_nodes = [nid for _, nid in results[:k]]
    return {"id": q["id"], "nodes": nearest_nodes}

# ---------------------------
# Update Edge Events
# ---------------------------
def handle_update(G, event):
    etype = event["type"]
    edge_id = event["edge_id"]

    to_update = [(u, v) for u, v, data in G.edges(data=True) if data.get("id") == edge_id]
    if not to_update:
        return {"done": False}

    if etype == "remove_edge":
        for u, v in to_update:
            if G.has_edge(u, v):
                G.remove_edge(u, v)
        return {"done": True}

    if etype == "modify_edge" and "patch" in event:
        patch = event["patch"]
        for u, v in to_update:
            for key, val in patch.items():
                G[u][v][key] = val
        return {"done": True}

    return {"done": False}

# ---------------------------
# Process all events
# ---------------------------
output_results = []

for event in query_data["events"]:
    qtype = event["type"]
    start_t = time.time()

    if qtype == "shortest_path":
        result = shortest_path_query(G, event)
    elif qtype == "knn":
        result = knn_query(G, event)
    elif qtype in ("remove_edge", "modify_edge"):
        result = handle_update(G, event)
    else:
        result = {"done": False, "error": f"Unknown query type: {qtype}"}

    result["processing_time_ms"] = round((time.time() - start_t) * 1000, 3)
    output_results.append(result)

# ---------------------------
# Write output JSON
# ---------------------------
final_output = {
    "meta": query_data.get("meta", {}),
    "responses": output_results
}

with open(OUTPUT_FILE, "w") as f:
    json.dump(final_output, f, indent=2)

print(f"✅ Expected Phase 1 output written to {OUTPUT_FILE}")
