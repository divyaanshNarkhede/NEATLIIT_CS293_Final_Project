import json
import os
import sys
import networkx as nx
import argparse  # 🔹 Added for command line arguments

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
        # Ensure we use the exact same weight property as the C++ code
        length = edge.get("length", 1.0)
        
        # Add forward edge
        G.add_edge(u, v, weight=length, id=edge["id"])
        
        # Add backward edge if not one-way
        if not edge.get("oneway", False):
            G.add_edge(v, u, weight=length, id=edge["id"])
            
    print(f"✅ Loaded graph: {G.number_of_nodes()} nodes, {G.number_of_edges()} edges")
    return G

# ---------------------------
# Find Exact Shortest Distance
# ---------------------------
def find_shortest_distance(G, source, target):
    print(f"\n🔍 Finding shortest distance from {source} → {target}...\n")

    try:
        # Calculate exact distance using Dijkstra's Algorithm
        distance = nx.dijkstra_path_length(G, source, target, weight='weight')
        
        # Optional: Get the actual path to verify nodes
        path = nx.dijkstra_path(G, source, target, weight='weight')
        
        print(f"✅ Shortest Distance: {distance}")
        print(f"📍 Path: {path}")
        print("-" * 40)

    except nx.NetworkXNoPath:
        print(f"❌ No path found between {source} and {target} (Distance: -1).")
    except Exception as e:
        print(f"❌ Error during search: {e}")

# ---------------------------
# Main Execution
# ---------------------------
if __name__ == "__main__":
    # 🔹 Parse Command Line Arguments
    parser = argparse.ArgumentParser(description="Find shortest path between two nodes.")
    parser.add_argument("source", type=int, help="The Source Node ID")
    parser.add_argument("target", type=int, help="The Target Node ID")
    
    args = parser.parse_args()

    SOURCE_NODE = args.source
    TARGET_NODE = args.target

    # Load Graph
    G = load_graph(GRAPH_FILE)
    
    # Validate Nodes
    if SOURCE_NODE not in G:
        print(f"❌ Source node {SOURCE_NODE} does not exist in the graph.")
    elif TARGET_NODE not in G:
        print(f"❌ Target node {TARGET_NODE} does not exist in the graph.")
    else:
        find_shortest_distance(G, SOURCE_NODE, TARGET_NODE)