#include "Graph.hpp"

// ==========================================
// 1. Core Algorithm: Dijkstra with Penalties
// ==========================================
PathData KShortestPathsHeuristic::dijkstra(int source, int target, 
                         const std::unordered_map<int, double>& penalty_map, 
                         const std::set<int>& forbidden_nodes) const {
    
    // Validate inputs
    if (source < 0 || source >= graph.numnodes || target < 0 || target >= graph.numnodes) 
        return {{}, {}, std::numeric_limits<double>::infinity()};
    
    if (forbidden_nodes.count(source) || forbidden_nodes.count(target)) 
        return {{}, {}, std::numeric_limits<double>::infinity()};

    const double INF = std::numeric_limits<double>::infinity();
    
    // Data structures for Dijkstra
    std::vector<double> dist(graph.numnodes, INF);
    std::vector<int> prev_node(graph.numnodes, -1);
    std::vector<int> prev_edge(graph.numnodes, -1); 
    
    dist[source] = 0;

    using DI = std::pair<double, int>;
    std::priority_queue<DI, std::vector<DI>, std::greater<DI>> pq;
    pq.push({0, source});

    while (!pq.empty()) {
        double d = pq.top().first;
        int u = pq.top().second;
        pq.pop();

        if (d > dist[u]) continue;
        if (u == target) break;

        // Iterate neighbors
        auto it = graph.adjList.find(u);
        if (it == graph.adjList.end()) continue;

        for (const Edge& edge : it->second) {
            // Skip if edge/node is invalid
            if (forbidden_nodes.count(edge.final)) continue;

            // HEURISTIC WEIGHT CALCULATION
            double weight = edge.length;
            
            // Check if this edge has a penalty and apply multiplier
            auto p_it = penalty_map.find(edge.id);
            if (p_it != penalty_map.end()) {
                weight *= p_it->second; 
            }

            double new_dist = d + weight;

            if (new_dist < dist[edge.final]) {
                dist[edge.final] = new_dist;
                prev_node[edge.final] = u;
                prev_edge[edge.final] = edge.id;
                pq.push({new_dist, edge.final});
            }
        }
    }

    if (dist[target] == INF) return {{}, {}, INF};

    // ============================================================
    // FIXED: Reconstruct path using ORIGINAL lengths (Not Penalized)
    // ============================================================
    std::vector<int> reverse_nodes;
    std::vector<int> reverse_edges;
    double true_length = 0.0;

    int curr = target;
    while (curr != source) {
        reverse_nodes.push_back(curr);
        int eid = prev_edge[curr];
        reverse_edges.push_back(eid);
        
        int parent = prev_node[curr];
        if (parent != -1) {
            bool edge_found = false;
            auto parent_it = graph.adjList.find(parent);
            if (parent_it != graph.adjList.end()) {
                for(const auto& e : parent_it->second) {
                    if (e.id == eid) {
                        // CRITICAL: Use e.length, not the penalized 'weight' used in Dijkstra
                        true_length += e.length;
                        edge_found = true;
                        break;
                    }
                }
            }
            if (!edge_found) {
                return {{}, {}, INF}; // Should not happen in valid graph
            }
        }
        curr = parent;
    }
    reverse_nodes.push_back(source);

    // Reverse to get correct order (Source -> Target)
    std::vector<int> path_nodes(reverse_nodes.rbegin(), reverse_nodes.rend());
    std::vector<int> path_edges(reverse_edges.rbegin(), reverse_edges.rend());

    return {path_nodes, path_edges, true_length};
}

// ==========================================
// 2. Candidate Generation: Iterative Penalty
// ==========================================
std::vector<PathData> KShortestPathsHeuristic::iterative_penalty_method(int source, int target, int k) {
    std::vector<PathData> candidates;
    std::unordered_map<int, double> penalty_map; 
    PathHash hasher;
    std::unordered_set<size_t> seen_hashes;

    // Tuning Parameters [cite: 76]
    // 1.20 is a gentle penalty allowing slight deviations.
    const double PENALTY_MULTIPLIER = 1.20; 
    const int MAX_CANDIDATES = std::max(k * 3, 10); 

    // 1. Find True Shortest Path
    PathData sp = dijkstra(source, target, penalty_map, {});
    if (sp.length == std::numeric_limits<double>::infinity()) return {};
    
    candidates.push_back(sp);
    seen_hashes.insert(hasher(sp.nodes));

    // ============================================================
    // FIXED: Added Convergence Detection to prevent infinite loops
    // ============================================================
    int consecutive_duplicates = 0;
    for (int i = 0; i < MAX_CANDIDATES && consecutive_duplicates < 5; ++i) {
        // Penalize edges of the LAST found path
        const PathData& last_path = candidates.back();
        for (int eid : last_path.edge_id) {
            double current_p = penalty_map.count(eid) ? penalty_map[eid] : 1.0;
            penalty_map[eid] = current_p * PENALTY_MULTIPLIER;
        }

        PathData next_path = dijkstra(source, target, penalty_map, {});

        if (next_path.length == std::numeric_limits<double>::infinity()) break;

        size_t h = hasher(next_path.nodes);
        if (seen_hashes.find(h) == seen_hashes.end()) {
            candidates.push_back(next_path);
            seen_hashes.insert(h);
            consecutive_duplicates = 0; // Reset counter
        } else {
            consecutive_duplicates++;
            // Aggressive penalty if stuck finding the same path
            for (int eid : last_path.edge_id) {
                penalty_map[eid] *= 1.5; 
            }
        }
    }
    return candidates;
}

// ==========================================
// 3. Scoring & Selection Logic
// ==========================================
double KShortestPathsHeuristic::calculate_edge_overlap(const std::vector<int>& edges1, const std::vector<int>& edges2) const {
    if (edges1.empty() || edges2.empty()) return 0.0;
    
    std::unordered_set<int> set2(edges2.begin(), edges2.end());
    int common_edges = 0;
    for (int edge_id : edges1) {
        if (set2.count(edge_id)) common_edges++;
    }
    return (static_cast<double>(common_edges) * 100.0) / edges1.size();
}

std::vector<PathData> KShortestPathsHeuristic::select_paths_with_heuristic(
    const std::vector<PathData>& candidate_paths,
    int k, double overlap_threshold, double shortest_length) const {

    if (candidate_paths.empty()) return {};
    if (candidate_paths.size() <= static_cast<size_t>(k)) return candidate_paths;

    size_t n = candidate_paths.size();
    
    // Optimization: Precompute overlaps in Upper Triangle
    std::vector<std::vector<double>> overlap_matrix(n, std::vector<double>(n, 0.0));
    for(size_t i = 0; i < n; ++i) {
        for(size_t j = i + 1; j < n; ++j) {
            double overlap = calculate_edge_overlap(candidate_paths[i].edge_id, candidate_paths[j].edge_id);
            overlap_matrix[i][j] = overlap;
            overlap_matrix[j][i] = overlap;
        }
    }

    std::vector<PathData> selected;
    std::vector<int> selected_indices;
    
    // Step 1: Always include the true Shortest Path (Index 0) [cite: 341]
    selected.push_back(candidate_paths[0]);
    selected_indices.push_back(0);

    // Step 2: Greedily select remaining k-1 paths
    while (selected.size() < static_cast<size_t>(k)) {
        double min_system_penalty = std::numeric_limits<double>::max();
        int best_idx = -1;

        for (size_t i = 1; i < n; ++i) {
            bool already_picked = false;
            for(int idx : selected_indices) {
                if(static_cast<int>(i) == idx) { already_picked = true; break; }
            }
            if(already_picked) continue;

            std::vector<int> test_indices = selected_indices;
            test_indices.push_back(i);
            
            double current_total_penalty = 0.0;
            
            // Calculate Total Penalty [cite: 348-349]
            for (int p_idx : test_indices) {
                // Overlap Penalty [cite: 345]
                double overlap_count = 0;
                for (int q_idx : test_indices) {
                    if (p_idx == q_idx) continue;
                    if (overlap_matrix[p_idx][q_idx] > overlap_threshold) {
                        overlap_count += 1.0;
                    }
                }

                // Distance Penalty 
                double len = candidate_paths[p_idx].length;
                double pct_diff = (len - shortest_length) / shortest_length * 100.0;
                double dist_penalty = (pct_diff / 100.0) + 0.1;

                // Combined Penalty
                current_total_penalty += (overlap_count * dist_penalty);
            }

            if (current_total_penalty < min_system_penalty) {
                min_system_penalty = current_total_penalty;
                best_idx = i;
            }
        }

        if (best_idx != -1) {
            selected.push_back(candidate_paths[best_idx]);
            selected_indices.push_back(best_idx);
        } else {
            break;
        }
    }
    return selected;
}

// ==========================================
// 4. Main Handler
// ==========================================
json KShortestPathsHeuristic::k_shortest_paths_heuristic(const json& query) {
    int source = query.value("source", -1);
    int destination = query.value("target", -1);
    int k = query.value("k", 3);
    double overlap_threshold = query.value("overlap_threshold", 60.0);

    json output;
    output["id"] = query["id"];
    output["paths"] = json::array();

    if (source == -1 || destination == -1 || k <= 0) {
        output["error"] = "Invalid input parameters";
        return output;
    }

    // 1. Generate Candidate Pool
    std::vector<PathData> candidates = iterative_penalty_method(source, destination, k);

    if (candidates.empty()) {
        output["error"] = "No paths found between source and target";
        return output;
    }

    // 2. Select Best Subset
    double true_shortest_len = candidates[0].length;
    std::vector<PathData> final_paths = select_paths_with_heuristic(candidates, k, overlap_threshold, true_shortest_len);

    // 3. Format Output JSON [cite: 330-339]
    for (const auto& p : final_paths) {
        output["paths"].push_back({
            {"path", p.nodes},
            {"length", std::round(p.length * 1000.0) / 1000.0} // Round to 3 decimal places
        });
    }

    return output;
}

// ==========================================
// 5. Graph Wrapper (Linker Fix)
// ==========================================
json Graph::k_shortest_paths_heuristic(const json& query) {
    KShortestPathsHeuristic solver(*this);
    return solver.k_shortest_paths_heuristic(query);
}