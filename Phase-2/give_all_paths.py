import json
import os
import sys
import networkx as nx
import argparse

# ---------------------------
# Configuration
# ---------------------------
INPUT_DIR = "inputs"
GRAPH_FILE = os.path.join(INPUT_DIR, "graph.json")

# ---------------------------
# Load Graph
# ---------------------------
def load_graph(json_path):
    if not os.path.exists(json_path):
        print(f"❌ Error: File '{json_path}' not found.")
        sys.exit(1)

    with open(json_path, "r") as f:
        graph_data = json.load(f)

    G = nx.DiGraph()
    for edge in graph_data.get("edges", []):
        u, v = edge["u"], edge["v"]
        G.add_edge(u, v)
        # Handle bidirectional edges
        if not edge.get("oneway", False):
            G.add_edge(v, u)

    print(f"✅ Loaded graph: {G.number_of_nodes()} nodes, {G.number_of_edges()} edges")
    return G

# ---------------------------
# Find and Print All Paths
# ---------------------------
def all_paths(G, source, target, max_depth=None, max_paths=None):
    """
    Generate all simple paths between source and target using NetworkX's optimized generator.
    """
    print(f"\n🔍 Searching all simple paths from {source} → {target}")
    
    constraints = []
    if max_depth: constraints.append(f"Max Depth: {max_depth}")
    if max_paths: constraints.append(f"Stop after: {max_paths} paths")
    print(f"   Constraints: {', '.join(constraints) if constraints else 'None (Finding ALL paths)'}...\n")

    # nx.all_simple_paths returns a generator (it doesn't calculate everything at once)
    # It handles cycles automatically by ensuring paths are 'simple' (no repeated nodes)
    try:
        path_generator = nx.all_simple_paths(G, source, target, cutoff=max_depth)
    except nx.NodeNotFound as e:
        print(f"❌ Error: {e}")
        return

    paths_found = 0

    for path in path_generator:
        paths_found += 1
        print(f"Path {paths_found}: {path}")

        # Stop if we hit the user-defined limit
        if max_paths and paths_found >= max_paths:
            print(f"\n⚠️  Limit of {max_paths} paths reached. Stopping search.")
            break

    if paths_found == 0:
        print("❌ No paths found within the given constraints.")
    else:
        print(f"\n✅ Done. Total paths found: {paths_found}")

# ---------------------------
# Main Execution
# ---------------------------
if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Find all simple paths between two nodes.")
    
    # Required arguments
    parser.add_argument("source", type=int, help="Source Node ID")
    parser.add_argument("target", type=int, help="Target Node ID")
    
    # Optional arguments
    parser.add_argument("--limit", type=int, default=100, 
                        help="Max number of paths to find. Set to 0 for UNLIMITED (find all). Default: 100")
    parser.add_argument("--depth", type=int, default=None, 
                        help="Max depth/length of path. Default: None (no depth limit)")

    args = parser.parse_args()

    # Load Graph
    G_loaded = load_graph(GRAPH_FILE)

    # Validate Nodes (NetworkX will raise error in generator, but good to check early)
    if args.source not in G_loaded:
        print(f"❌ Source node {args.source} does not exist in the graph.")
    elif args.target not in G_loaded:
        print(f"❌ Target node {args.target} does not exist in the graph.")
    else:
        # Treat limit=0 as None (Unlimited)
        limit = args.limit if args.limit > 0 else None
        
        all_paths(G_loaded, args.source, args.target, args.depth, limit)