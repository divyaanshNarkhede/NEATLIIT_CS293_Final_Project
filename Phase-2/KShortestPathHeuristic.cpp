#include "Graph.hpp"
#include <queue>
#include <cmath>
#include <algorithm>
#include <iostream>
#include <unordered_set>
#include <unordered_map>
#include <limits>
#include <set>

using json = nlohmann::json;

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

double KShortestPathsHeuristic::heuristic(int node, int target) const {
    if (node < 0 || node >= graph.numnodes || target < 0 || target >= graph.numnodes) {
        return 0.0;
    }

    const double METERS_PER_DEG_LAT = 111139.0;
    
    double dlat = graph.nodes[target].latitude - graph.nodes[node].latitude;
    double dlon = graph.nodes[target].longitude - graph.nodes[node].longitude;
    
    double avg_lat_rad = (graph.nodes[node].latitude + graph.nodes[target].latitude) / 2.0 * (M_PI / 180.0);
    double lat_scale = std::cos(avg_lat_rad);
    
    double y = dlat * METERS_PER_DEG_LAT;
    double x = dlon * METERS_PER_DEG_LAT * lat_scale;
    
    return std::sqrt(x*x + y*y);
}

PathData KShortestPathsHeuristic::aStarSearch(int source, int target,
                         const std::unordered_map<int,double>& penalty_map,
                         const std::set<int>& forbidden_nodes) const {
    const double INF = std::numeric_limits<double>::infinity();
    
    if (source < 0 || source >= graph.numnodes || target < 0 || target >= graph.numnodes)
        return {{},{},INF};
    if (forbidden_nodes.count(source) || forbidden_nodes.count(target))
        return {{},{},INF};

    std::vector<double> g_score(graph.numnodes, INF);
    std::vector<int> prev_node(graph.numnodes, -1);
    std::vector<int> prev_edge(graph.numnodes, -1);
    
    g_score[source] = 0.0;

    using PII = std::pair<double, int>;
    std::priority_queue<PII, std::vector<PII>, std::greater<PII>> open_set;
    
    open_set.push({heuristic(source, target), source});

    while(!open_set.empty()) {
        auto [f_curr, u] = open_set.top();
        open_set.pop();

        if (g_score[u] < (f_curr - heuristic(u, target)) - 1e-5) continue;
        if (u == target) break;

        auto it = graph.adjList.find(u);
        if (it == graph.adjList.end()) continue;

        for (const Edge& edge : it->second) {
            if (forbidden_nodes.count(edge.final)) continue;
            
            double weight = edge.length;
            auto p_it = penalty_map.find(edge.id);
            if (p_it != penalty_map.end()) weight *= p_it->second;

            double tentative_g = g_score[u] + weight;

            if (tentative_g < g_score[edge.final]) {
                prev_node[edge.final] = u;
                prev_edge[edge.final] = edge.id;
                g_score[edge.final] = tentative_g;
                double f_new = tentative_g + heuristic(edge.final, target);
                open_set.push({f_new, edge.final});
            }
        }
    }

    if (g_score[target] == INF) return {{},{},INF};

    std::vector<int> reverse_nodes;
    std::vector<int> reverse_edges;
    double true_length = 0.0;

    int curr = target;
    while(curr != source) {
        reverse_nodes.push_back(curr);
        int eid = prev_edge[curr];
        reverse_edges.push_back(eid);
        int parent = prev_node[curr];
        
        if (parent == -1 && curr != source) return {{},{},INF}; 

        bool found = false;
        auto parent_it = graph.adjList.find(parent);
        if (parent_it != graph.adjList.end()) {
            for(const auto& e : parent_it->second) {
                if (e.id == eid) {
                    true_length += e.length;
                    found = true;
                    break;
                }
            }
        }
        if (!found) return {{},{},INF};
        curr = parent;
    }
    reverse_nodes.push_back(source);

    return {
        std::vector<int>(reverse_nodes.rbegin(), reverse_nodes.rend()),
        std::vector<int>(reverse_edges.rbegin(), reverse_edges.rend()),
        true_length
    };
}

std::vector<PathData> KShortestPathsHeuristic::iterative_penalty_method(int source, int target, int k) {
    std::vector<PathData> candidates;
    std::unordered_map<int, double> penalty_map;
    PathHash hasher;
    std::unordered_set<size_t> seen_hashes;

    const size_t TARGET_CANDIDATES = (size_t)k; 
    const int MAX_ATTEMPTS = std::max(200, k * 20);

    const double BASE_PENALTY = 1.2;
    const double DUPLICATE_SCALE = 100.0;

    PathData sp = aStarSearch(source, target, penalty_map, {});
    if (sp.length == std::numeric_limits<double>::infinity()) return {};
    
    candidates.push_back(sp);
    seen_hashes.insert(hasher(sp.nodes));

    int attempts = 0;

    while (candidates.size() < TARGET_CANDIDATES + 5 && attempts < MAX_ATTEMPTS) {
        attempts++;
        
        PathData next_path = aStarSearch(source, target, penalty_map, {});
        
        if (next_path.length == std::numeric_limits<double>::infinity()) break;

        size_t h = hasher(next_path.nodes);

        if (seen_hashes.find(h) == seen_hashes.end()) {
            candidates.push_back(next_path);
            seen_hashes.insert(h);

            for (int eid : next_path.edge_id) {
                double current = penalty_map.count(eid) ? penalty_map[eid] : 1.0;
                penalty_map[eid] = current * BASE_PENALTY;
            }
        } else {
            for (int eid : next_path.edge_id) {
                 double current = penalty_map.count(eid) ? penalty_map[eid] : 1.0;
                 penalty_map[eid] = current * DUPLICATE_SCALE;
            }
        }
    }
    
    return candidates;
}

double KShortestPathsHeuristic::calculate_edge_overlap(const std::vector<int>& edges1, const std::vector<int>& edges2) const {
    if (edges1.empty() || edges2.empty()) return 0.0;
    
    const std::vector<int>* small = &edges1;
    const std::vector<int>* large = &edges2;
    
    if (edges1.size() > edges2.size()) {
        small = &edges2;
        large = &edges1;
    }

    std::unordered_set<int> set_large(large->begin(), large->end());
    int common_edges = 0;
    
    for (int edge_id : *small) {
        if (set_large.count(edge_id)) common_edges++;
    }
    
    return (double(common_edges) * 100.0) / edges1.size();
}

std::vector<PathData> KShortestPathsHeuristic::select_paths_with_heuristic(
    const std::vector<PathData>& candidate_paths,
    int k, double overlap_threshold, double shortest_length) const {

    if (candidate_paths.empty()) return {};
    if (candidate_paths.size() <= (size_t)k) return candidate_paths;

    size_t n = candidate_paths.size();
    std::vector<std::vector<double>> overlap_matrix(n, std::vector<double>(n, 0.0));

    for(size_t i = 0; i < n; ++i) {
        for(size_t j = i + 1; j < n; ++j) {
            double ov = calculate_edge_overlap(candidate_paths[i].edge_id, candidate_paths[j].edge_id);
            overlap_matrix[i][j] = ov;
            overlap_matrix[j][i] = ov;
        }
    }

    std::vector<PathData> selected;
    std::vector<int> selected_indices;
    std::vector<bool> is_selected(n, false);

    selected.push_back(candidate_paths[0]);
    selected_indices.push_back(0);
    is_selected[0] = true;

    while(selected.size() < (size_t)k) {
        double min_system_penalty = std::numeric_limits<double>::max();
        int best_idx = -1;

        for (size_t i = 1; i < n; ++i) {
            if (is_selected[i]) continue;

            double overlap_count = 0;
            
            for (int existing_idx : selected_indices) {
                if (overlap_matrix[i][existing_idx] > overlap_threshold) {
                     overlap_count += 1.0;
                }
            }

            double len = candidate_paths[i].length;
            double pct_diff = (len - shortest_length) / shortest_length * 100.0;
            double dist_penalty = (pct_diff / 100.0) + 0.1; 
            
            double current_candidate_penalty = (overlap_count + 1.0) * dist_penalty;

            if (current_candidate_penalty < min_system_penalty) {
                min_system_penalty = current_candidate_penalty;
                best_idx = i;
            }
        }

        if (best_idx != -1) {
            selected.push_back(candidate_paths[best_idx]);
            selected_indices.push_back(best_idx);
            is_selected[best_idx] = true;
        } else {
            break;
        }
    }

    if (selected.size() < (size_t)k) {
        for (size_t i = 1; i < n; ++i) {
            if (selected.size() >= (size_t)k) break;
            if (!is_selected[i]) {
                selected.push_back(candidate_paths[i]);
                is_selected[i] = true;
            }
        }
    }

    return selected;
}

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

    std::vector<PathData> candidates = iterative_penalty_method(source, destination, k);
    
    if (candidates.empty()) {
        output["error"] = "No paths found between source and target";
        return output;
    }

    double true_shortest_len = candidates[0].length;

    std::vector<PathData> final_paths =
        select_paths_with_heuristic(candidates, k, overlap_threshold, true_shortest_len);

    for (const auto& p : final_paths) {
        output["paths"].push_back({
            {"path", p.nodes},
            {"length", std::round(p.length * 1000.0) / 1000.0}
        });
    }

    return output;
}

json Graph::k_shortest_paths_heuristic(const json& query) {
    KShortestPathsHeuristic solver(*this);
    return solver.k_shortest_paths_heuristic(query);
}
