#include "Graph.hpp"

struct PathDataCompare {
    bool operator()(const PathData& a, const PathData& b) const {
        return a.length > b.length;
    }
};

std::optional<Edge> Graph::get_edge(int u, int v) const {
    auto it = adjList.find(u);
    if (it == adjList.end()) return std::nullopt;

    for (const Edge& edge : it->second) {
        if (edge.final == v && edge.isActive) {
            return edge;
        }
    }
    return std::nullopt;
}


double Graph::calculate_path_length(const std::vector<int>& path_nodes) const {
    double length = 0;
    for (size_t i = 0; i < path_nodes.size() - 1; i++) {
        auto edge_opt = get_edge(path_nodes[i], path_nodes[i + 1]);
        if (edge_opt) {
            length += edge_opt->length;
        } else {
            return std::numeric_limits<double>::infinity();
        }
    }
    return length;
}

std::vector<int> Graph::calculate_path_edges(const std::vector<int>& path_nodes) const {
    std::vector<int> edge_ids;
    for (size_t i = 0; i < path_nodes.size() - 1; i++) {
        auto edge_opt = get_edge(path_nodes[i], path_nodes[i + 1]);
        if (edge_opt) {
            edge_ids.push_back(edge_opt->id);
        } else {
            // handle missing edge gracefully
            return {};
        }
    }
    return edge_ids;
}

PathData Graph::dijkstra(int source, int target, const std::set<std::pair<int, int>>& forbidden_edges) const {
    if (source < 0 || source >= numnodes || target < 0 || target >= numnodes) {
        return {{}, {}, std::numeric_limits<double>::infinity()};
    }
    
    const double INF = std::numeric_limits<double>::infinity();
    std::unordered_map<int, double> dist;
    std::unordered_map<int, int> prev;
    
    dist[source] = 0;

    using DI = std::pair<double, int>;
    std::priority_queue<DI, std::vector<DI>, std::greater<DI>> pq;
    pq.push({0, source});

    while (!pq.empty()) {
        double current_dist = pq.top().first;
        int u = pq.top().second;
        pq.pop();

        if (u == target) break;
        
        if (dist.count(u) && current_dist > dist.at(u)) continue;

        auto it = adjList.find(u);
        if (it == adjList.end()) continue;

        for (const Edge& edge : it->second) {
            if (!edge.isActive) continue;

            // Check if this edge is forbidden (only if forbidden_edges is provided)
            if (!forbidden_edges.empty() && forbidden_edges.count({u, edge.final}) > 0) {
                continue;
            }

            int v = edge.final;
            double new_dist = current_dist + edge.length;

            if (!dist.count(v) || new_dist < dist.at(v)) {
                dist[v] = new_dist;
                prev[v] = u;
                pq.push({new_dist, v});
            }
        }
    }

    if (!dist.count(target)) {
        return {{}, {}, INF};
    }

    std::vector<int> path_nodes;
    int curr = target;
    while (curr != source) {
        path_nodes.push_back(curr);
        curr = prev[curr];
    }
    path_nodes.push_back(source);
    std::reverse(path_nodes.begin(), path_nodes.end());

    std::vector<int> path_edges = calculate_path_edges(path_nodes);
    
    return {path_nodes, path_edges, dist.at(target)};
}

bool Graph::path_list_contains(const std::vector<PathData>& container, const PathData& path) const {
    for (const auto& p : container) {
        if (p.nodes == path.nodes) return true;
    }
    return false;
}

std::vector<PathData> Graph::yens_algorithm(int source, int target, int k) {
    std::vector<PathData> A;
    std::priority_queue<PathData, std::vector<PathData>, PathDataCompare> B;
    std::set<std::vector<int>> B_nodes;

    // Use the unified dijkstra with empty forbidden_edges set
    PathData first_path = dijkstra(source, target, {});
    if (first_path.length == std::numeric_limits<double>::infinity()) {
        return {};
    }
    A.push_back(first_path);

    for (int ki = 1; ki < k; ki++) {
        const PathData& prev_path = A[ki - 1];

        for (size_t i = 0; i < prev_path.nodes.size() - 1; i++) {
            int spurNode = prev_path.nodes[i];
            
            std::vector<int> rootPathNodes(prev_path.nodes.begin(), prev_path.nodes.begin() + i + 1);
            
            std::set<std::pair<int, int>> forbidden_edges;
            
            for (const auto& path : A) {
                if (path.nodes.size() > i + 1 &&
                    std::equal(rootPathNodes.begin(), rootPathNodes.end(), path.nodes.begin())) {
                    
                    int next_node = path.nodes[i + 1];
                    forbidden_edges.insert({spurNode, next_node});
                }
            }
            
            // Use the unified dijkstra with forbidden_edges set
            PathData spur_path = dijkstra(spurNode, target, forbidden_edges);

            if (spur_path.length != std::numeric_limits<double>::infinity()) {
                std::vector<int> total_path_nodes = rootPathNodes;
                total_path_nodes.insert(total_path_nodes.end(),
                                        spur_path.nodes.begin() + 1,
                                        spur_path.nodes.end());
                
                double total_length = calculate_path_length(total_path_nodes);
                std::vector<int> total_edge_ids = calculate_path_edges(total_path_nodes);
                
                PathData candidate_path = {total_path_nodes, total_edge_ids, total_length};

                if (!path_list_contains(A, candidate_path) && 
                    B_nodes.find(candidate_path.nodes) == B_nodes.end()) {
                    B.push(candidate_path);
                    B_nodes.insert(candidate_path.nodes);
                }
            }
        }

        if (B.empty()) break;

        PathData next_best = B.top();
        B.pop();
        B_nodes.erase(next_best.nodes);
        A.push_back(next_best);
    }

    return A;
}

double Graph::calculate_edge_overlap(const std::vector<int>& edges1, const std::vector<int>& edges2) const {
    if (edges1.empty()) {
        return 0.0;
    }
    
    std::unordered_set<int> set2(edges2.begin(), edges2.end());
    int common_edges = 0;
    for (int edge_id : edges1) {
        if (set2.count(edge_id)) {
            common_edges++;
        }
    }
    return (common_edges * 100.0) / edges1.size();
}

double Graph::calculate_total_penalty(const std::vector<PathData>& current_selection,
                                      const PathData& candidate, double overlap_threshold,
                                      double shortest_length) const {
    double total_penalty = 0;

    std::vector<PathData> temp_selection = current_selection;
    temp_selection.push_back(candidate);

    for (size_t i = 0; i < temp_selection.size(); i++) {
        double overlap_penalty = 0;

        for (size_t j = 0; j < temp_selection.size(); j++) {
            if (i == j) continue;

            double overlap_percentage = calculate_edge_overlap(temp_selection[i].edge_id,
                                                                 temp_selection[j].edge_id);
            if (overlap_percentage > overlap_threshold) {
                overlap_penalty += 1.0;
            }
        }

        double distance_penalty = (temp_selection[i].length - shortest_length) / shortest_length / 100.0 + 0.1;
        total_penalty += overlap_penalty * distance_penalty;
    }
    return total_penalty;
}

std::vector<PathData> Graph::select_paths_with_heuristic(
    const std::vector<PathData>& candidate_paths,
    int k, double overlap_threshold,
    double shortest_length) const {

    if (candidate_paths.empty()) return {};
    if (candidate_paths.size() <= (size_t)k) return candidate_paths;

    std::vector<PathData> selected;
    selected.push_back(candidate_paths[0]);

    struct CandidateInfo {
        int index;
        double dist_penalty;
        double overlap_count;
        double current_score;

        bool operator<(const CandidateInfo& other) const {
            if (current_score != other.current_score) {
                return current_score < other.current_score;
            }
            return index < other.index;
        }
    };

    std::set<CandidateInfo> pq;
    std::vector<CandidateInfo> candidate_info_lookup(candidate_paths.size());

    const PathData& s0 = selected[0];

    for (size_t j = 1; j < candidate_paths.size(); ++j) {
        const PathData& candidate = candidate_paths[j];
        
        double dist_pen = (candidate.length - shortest_length) / shortest_length / 100.0 + 0.1;
        double overlap_count = 0;
        
        if (calculate_edge_overlap(candidate.edge_id, s0.edge_id) > overlap_threshold) {
            overlap_count = 1.0;
        }

        double score = (overlap_count > 0) ? (overlap_count * dist_pen) : dist_pen;
        
        CandidateInfo info = {static_cast<int>(j), dist_pen, overlap_count, score};
        
        candidate_info_lookup[j] = info;
        pq.insert(info);
    }

    for (int i = 1; i < k && !pq.empty(); i++) {
        auto it_best = pq.begin();
        int best_index = it_best->index;
        
        const PathData& new_selected_path = candidate_paths[best_index];
        selected.push_back(new_selected_path);
        
        pq.erase(it_best);
        candidate_info_lookup[best_index].index = -1;

        std::vector<CandidateInfo> candidates_to_update;
        for(const auto& info : pq) {
            candidates_to_update.push_back(info);
        }
        
        for (const auto& old_info : candidates_to_update) {
            const PathData& candidate_to_check = candidate_paths[old_info.index];
            
            if (calculate_edge_overlap(candidate_to_check.edge_id, new_selected_path.edge_id) > overlap_threshold) {
                pq.erase(old_info);
                
                CandidateInfo new_info = old_info;
                new_info.overlap_count += 1.0;
                new_info.current_score = new_info.overlap_count * new_info.dist_penalty;
                
                pq.insert(new_info);
                candidate_info_lookup[new_info.index] = new_info;
            }
        }
    }

    return selected;
}

Graph::Graph(const json& graphdata) {
    this->numnodes = graphdata["meta"]["nodes"];
    
    if (numnodes <= 0) {
        throw std::invalid_argument("Invalid number of nodes in graph data");
    }
    
    this->nodes.resize(this->numnodes);
    for (auto& jsonnode : graphdata["nodes"]) {
        Node N;
        N.id = jsonnode["id"];
        
        if (N.id < 0 || N.id >= numnodes) {
            throw std::out_of_range("Node ID out of range: " + std::to_string(N.id));
        }
        
        N.latitude = jsonnode["lat"];
        N.longitude = jsonnode["lon"];
        if (jsonnode.contains("pois")) {
            for (auto& poi : jsonnode["pois"]) {
                N.pois.push_back(poi);
            }
        }
        this->nodes[N.id] = N;
    }

    for (auto& jsonedge : graphdata["edges"]) {
        Edge E;
        E.id = jsonedge["id"];
        E.initial = jsonedge["u"];
        E.final = jsonedge["v"];
        E.length = jsonedge["length"];
        E.averagetime = jsonedge["average_time"];
        E.oneway = jsonedge["oneway"];
        E.roadtype = jsonedge["road_type"];
        E.isActive = true;
        if (jsonedge.contains("speed_profile")) {
            E.speedprofile.clear();
            for (auto& speed : jsonedge["speed_profile"]) {
                E.speedprofile.push_back(speed);
            }
        }
        this->adjList[E.initial].push_back(E);
        this->Edgelook[E.id].push_back({E.initial, this->adjList[E.initial].size() - 1});

        Edge fwd_rev = E;
        fwd_rev.initial = E.final;
        fwd_rev.final = E.initial;
        this->revAdjList[fwd_rev.initial].push_back(fwd_rev);

        if (!E.oneway) {
            Edge backward = E;
            backward.initial = E.final;
            backward.final = E.initial;

            this->adjList[backward.initial].push_back(backward);
            this->Edgelook[E.id].push_back({backward.initial, this->adjList[backward.initial].size() - 1});

            Edge back_rev = backward;
            back_rev.initial = backward.final;
            back_rev.final = backward.initial;
            this->revAdjList[back_rev.initial].push_back(back_rev);
        }
    }
}

json Graph::k_shortest_paths_heuristic(const json& query) {
    int source = query["source"];
    int destination = query["target"];
    int k = query["k"];

    double overlap_threshold = 60.0;
    if (query.contains("overlap_threshold") && query["overlap_threshold"].is_number()) {
        overlap_threshold = query["overlap_threshold"].get<double>();
    }

    json output;
    output["id"] = query["id"];
    output["paths"] = json::array();

    if (k <= 0) {
        output["possible"] = false;
        return output;
    }

    // Use the unified dijkstra function
    PathData shortest_path = dijkstra(source, destination, {});
    if (shortest_path.length == std::numeric_limits<double>::infinity()) {
        output["possible"] = false;
        return output;
    }

    int k_candidates = std::max(k * 5, 20); 
    std::vector<PathData> candidate_paths = yens_algorithm(source, destination, k_candidates);

    if (candidate_paths.empty()) {
        output["possible"] = false;
        return output;
    }
    std::vector<PathData> selected_paths = select_paths_with_heuristic(
        candidate_paths, k, overlap_threshold, shortest_path.length
    );

    for (const auto& p : selected_paths) {
        output["paths"].push_back({
            {"path", p.nodes},
            {"length", std::round(p.length * 1000.0) / 1000.0}
        });
    }
    output["possible"] = !selected_paths.empty();
    return output;
}
