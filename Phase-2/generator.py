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
OUTPUT_FILE = os.path.join(OUTPUT_DIR, "expected_phase2_output.json")

os.makedirs(OUTPUT_DIR, exist_ok=True)

# ---------------------------
# Load files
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
    u, v = edge["u"], edge["v"]
    length = edge.get("length", 1.0)
    G.add_edge(u, v, id=edge["id"], length=length)
    if not edge.get("oneway", False):
        G.add_edge(v, u, id=edge["id"], length=length)

print(f"✅ Graph loaded: {G.number_of_nodes()} nodes, {G.number_of_edges()} edges")

# ---------------------------
# K Shortest Paths (Yen)
# ---------------------------
def k_shortest_paths_yen(G, source, target, k, weight="length"):
    if not nx.has_path(G, source, target):
        return []
    paths = []
    try:
        for path in nx.shortest_simple_paths(G, source, target, weight=weight):
            length = sum(G[path[i]][path[i + 1]][weight] for i in range(len(path) - 1))
            paths.append({"path": path, "length": round(length, 3)})
            if len(paths) >= k:
                break
    except nx.NetworkXNoPath:
        return []
    return paths

# ---------------------------
# Approximate Shortest Paths
# ---------------------------
def approx_shortest_paths(G, queries, time_budget_ms, acceptable_error_pct):
    start_t = time.time()
    results = []
    for q in queries:
        src, dst = q["source"], q["target"]
        if not nx.has_path(G, src, dst):
            continue
        try:
            dist = nx.shortest_path_length(G, src, dst, weight="length")
        except nx.NetworkXNoPath:
            continue
        results.append({
            "source": src,
            "target": dst,
            "approx_shortest_distance": round(dist, 3)
        })
        elapsed = (time.time() - start_t) * 1000
        if elapsed > time_budget_ms:
            print(f"⏳ Time budget exceeded ({elapsed:.1f} ms > {time_budget_ms} ms). Stopping early.")
            break
    return results

# ---------------------------
# Process queries
# ---------------------------
outputs = []
for event in query_data["events"]:
    qtype = event["type"]
    qid = event["id"]
    start_q = time.time()

    if qtype == "k_shortest_paths":
        paths = k_shortest_paths_yen(G, event["source"], event["target"], event["k"])
        result = {"id": qid, "paths": paths}

    elif qtype == "k_shortest_paths_heuristic":
        paths = k_shortest_paths_yen(G, event["source"], event["target"], event["k"])
        result = {"id": qid, "paths": paths}

    elif qtype == "approx_shortest_path":
        distances = approx_shortest_paths(G, event["queries"],
                                          event["time_budget_ms"],
                                          event["acceptable_error_pct"])
        result = {"id": qid, "distances": distances}
    else:
        print(f"⚠️ Unknown query type: {qtype}")
        continue

    result["processing_time_ms"] = round((time.time() - start_q) * 1000, 3)
    outputs.append(result)
    print(f"✅ Processed query id={qid} type={qtype} in {result['processing_time_ms']} ms")

# ---------------------------
# Write output file
# ---------------------------
final_output = {
    "meta": query_data["meta"],
    "results": outputs
}

with open(OUTPUT_FILE, "w") as f:
    json.dump(final_output, f, indent=2)

print(f"\n🎯 Expected Phase 2 output written to: {OUTPUT_FILE}")
