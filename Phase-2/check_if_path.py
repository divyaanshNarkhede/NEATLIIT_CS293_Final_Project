import json
import os

# ---------------------------
# Configuration
# ---------------------------
INPUT_DIR = "inputs"
GRAPH_FILE = os.path.join(INPUT_DIR, "graph.json")

# Example path to validate
path_to_check = [
     7285,
            7199,
            6441,
            8041,
            8363,
            4533,
            9093,
            3833,
            504,
            4179,
            3995,
            9666,
            2035,
            8049,
            1534,
            3327,
            541,
            5268,
            2952,
            1640,
            6087,
            3673,
            9441,
            465,
            7259,
            5202,
            8577,
            4925,
            3215,
            7860,
            1813,
            5501,
            1184,
            3627,
            9254,
            6463,
            4903,
            3876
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
