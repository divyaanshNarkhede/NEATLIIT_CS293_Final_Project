import json
import os

# ---------------------------
# Configuration
# ---------------------------
INPUT_DIR = "inputs"
GRAPH_FILE = os.path.join(INPUT_DIR, "graph.json")

# Example path to validate
path_to_check = [
   120,
            94,
            140,
            68,
            159,
            146,
            0,
            10
            ]

# ---------------------------
# Load graph
# ---------------------------
with open(GRAPH_FILE, "r") as f:
    graph_data = json.load(f)

# Build adjacency dictionary for quick edge lookup
adjacency = {}

for edge in graph_data["edges"]:
    u, v = edge["u"], edge["v"]
    oneway = edge.get("oneway", False)

    if u not in adjacency:
        adjacency[u] = set()
    adjacency[u].add(v)

    if not oneway:  # If bidirectional
        if v not in adjacency:
            adjacency[v] = set()
        adjacency[v].add(u)

# ---------------------------
# Validate the path
# ---------------------------
def is_valid_path(path, adjacency):
    """
    Check if all consecutive pairs in path are valid edges in the graph.
    Returns (True/False, list of invalid_edges)
    """
    invalid_edges = []
    for i in range(len(path) - 1):
        u, v = path[i], path[i + 1]
        if u not in adjacency or v not in adjacency[u]:
            invalid_edges.append((u, v))
    return len(invalid_edges) == 0, invalid_edges

# ---------------------------
# Run validation
# ---------------------------
valid, invalid_edges = is_valid_path(path_to_check, adjacency)

if valid:
    print(f"✅ The path {path_to_check} is valid in the graph.")
else:
    print(f"❌ Invalid path detected!")
    print(f"Invalid edges (no direct connection): {invalid_edges}")
