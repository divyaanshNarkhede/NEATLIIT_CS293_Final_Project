import json
import sys
from typing import Dict, List, Any, Optional, Set, Tuple

# ==========================================
# CONFIGURATION
# ==========================================
DEFAULT_OVERLAP_THRESHOLD = 60.0 

def get_edges(path_nodes: List[int]) -> Set[Tuple[int, int]]:
    """
    Converts a list of node IDs into a set of directed edges (tuples).
    
    This assumes a simple, directed representation of road segments (u, v),
    consistent with parsing the output JSON path array.
    """
    if len(path_nodes) < 2:
        return set()
    return set((path_nodes[i], path_nodes[i+1]) for i in range(len(path_nodes) - 1))

def calculate_penalty_for_query(query_result: Dict[str, Any], default_threshold: float) -> Optional[Dict[str, Any]]:
    """
    Calculates the Total Penalty score for a single K Shortest Paths Heuristic query
    based on the project specification's formula.
    """
    query_id = query_result.get("id", "unknown")
    paths = query_result.get("paths", [])
    
    # Dynamically read the threshold from the query if provided, otherwise use default.
    threshold_pct = query_result.get("overlap_threshold", default_threshold)
    
    k = len(paths)

    if k == 0:
        return None

    # The first path (index 0) is assumed to be the baseline shortest path
    shortest_path_len = paths[0]["length"]
    
    # Pre-calculate the set of edges for all paths
    paths_edges = [get_edges(p["path"]) for p in paths]
    
    total_penalty_sum = 0.0
    path_breakdowns = []

    for i in range(k):
        current_len = paths[i]["length"]
        current_edges = paths_edges[i]
        total_edges_i = len(current_edges)
        
        # 1. Overlap Penalty (Overlap Count)
        overlap_count = 0
        for j in range(k):
            if i == j: continue
                
            common_edges = current_edges.intersection(paths_edges[j])
            
            # Percentage of common edges relative to the current path's length (total_edges_i)
            if total_edges_i > 0:
                overlap_pct = (len(common_edges) / total_edges_i) * 100.0
            else:
                overlap_pct = 0.0
            
            # Overlap Penalty is the count of other paths exceeding the threshold
            if overlap_pct > threshold_pct:
                overlap_count += 1
        
        overlap_penalty = float(overlap_count)

        # 2. Distance Penalty
        # Penalty: (percentage difference from shortest path length / 100) + 0.1
        if shortest_path_len > 0:
            percent_diff = ((current_len - shortest_path_len) / shortest_path_len) * 100.0
        else:
            percent_diff = 0.0
            
        distance_penalty = (percent_diff / 100.0) + 0.1

        # 3. Total Path Penalty
        # Final Penalty = Overlap Penalty * Distance Penalty
        final_path_penalty = overlap_penalty * distance_penalty
        total_penalty_sum += final_path_penalty
        
        path_breakdowns.append({
            "index": i,
            "length": current_len,
            "overlap_count": overlap_count,
            "dist_penalty_val": distance_penalty,
            "final_score": final_path_penalty
        })

    return {
        "id": query_id,
        "total_penalty": total_penalty_sum,
        "threshold_used": threshold_pct,
        "details": path_breakdowns
    }

def main():
    if len(sys.argv) < 3:
        print("Usage: python score_calculator.py <json_file> <query_id>")
        sys.exit(1)

    file_path = sys.argv[1]
    target_id_str = str(sys.argv[2])

    # Load JSON
    try:
        with open(file_path, 'r') as f:
            data = json.load(f)
    except Exception as e:
        print(f"Error reading file: {e}")
        sys.exit(1)

    # Handle various common output JSON structures
    queries = []
    if isinstance(data, dict):
        if "results" in data:
            queries = data["results"]
        elif "responses" in data:
            queries = data["responses"]
        else:
            # Assume the entire file is a single query result
            queries = [data]
    elif isinstance(data, list):
        queries = data

    # Find the Query
    target_query = None
    available_ids = []
    
    for q in queries:
        q_id = str(q.get("id"))
        available_ids.append(q_id)
        
        if q_id == target_id_str:
            # Must have 'paths' key to be a K-shortest path heuristic result
            if "paths" in q:
                target_query = q
                break
    
    if not target_query:
        print(f"Error: Query ID {target_id_str} not found (or has no 'paths' key).")
        if available_ids:
             print(f"IDs found in file: {', '.join(available_ids[:10])}...")
        sys.exit(1)

    # Calculate
    result = calculate_penalty_for_query(target_query, DEFAULT_OVERLAP_THRESHOLD)

    # Print Report
    print(f"\n{'='*60}")
    print(f" SCORING REPORT | Query ID: {result['id']} | Threshold: {result['threshold_used']:.1f}%")
    print(f"{'='*60}")
    print(f"{'Path #':<8} | {'Length (m)':<12} | {'Overlaps':<10} | {'Dist. Penalty':<15} | {'Path Score':<12}")
    print(f"{'-'*60}")

    for row in result['details']:
        print(f"{row['index']:<8} | {row['length']:<12.2f} | {row['overlap_count']:<10} | "
              f"{row['dist_penalty_val']:<15.4f} | {row['final_score']:<12.4f}")

    print(f"{'-'*60}")
    print(f" TOTAL PENALTY (Minimize): {result['total_penalty']:.5f}")
    print(f"{'='*60}\n")

if __name__ == "__main__":
    main()