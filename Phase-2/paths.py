import json
import os
import networkx as nx

# ---------------------------
# Configuration
# ---------------------------
INPUT_DIR = "inputs"
GRAPH_FILE = os.path.join(INPUT_DIR, "graph.json")

# 🔹 Change these for your query
SOURCE_NODE = 169
TARGET_NODE = 159

# Limits (to prevent explosion)
MAX_PATHS = 100
MAX_DEPTH = 15

# ---------------------------
# Load Graph
# ---------------------------
with open(GRAPH_FILE, "r") as f:
    graph_data = json.load(f)

G = nx.DiGraph()
for edge in graph_data["edges"]:
    u, v = edge["u"], edge["v"]
    G.add_edge(u, v)
    if not edge.get("oneway", False):
        G.add_edge(v, u)

print(f"✅ Loaded graph: {G.number_of_nodes()} nodes, {G.number_of_edges()} edges")

# ---------------------------
# Find and Print All Paths
# ---------------------------
def all_paths(G, source, target, max_depth=None, max_paths=None):
    """Generate all simple paths (no repeated nodes) between source and target."""
    paths_found = 0

    def dfs(node, target, visited, path):
        nonlocal paths_found
        if max_paths and paths_found >= max_paths:
            return
        if node == target:
            print(path)
            paths_found += 1
            return
        if max_depth and len(path) >= max_depth:
            return

        for neighbor in G.successors(node):
            if neighbor not in visited:
                visited.add(neighbor)
                path.append(neighbor)
                dfs(neighbor, target, visited, path)
                path.pop()
                visited.remove(neighbor)

    dfs(source, target, {source}, [source])


print(f"\n🔍 All paths from {SOURCE_NODE} → {TARGET_NODE}:\n")
all_paths(G, SOURCE_NODE, TARGET_NODE, MAX_DEPTH, MAX_PATHS)
