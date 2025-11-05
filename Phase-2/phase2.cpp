#include "Graph.hpp"

struct PathDataCompare {
    bool operator()(const PathData& a, const PathData& b) const {
        return a.length > b.length;
    }
};

const Edge* Graph::get_edge(int u, int v) const {
    auto it = adjList.find(u);
    if (it != adjList.end()) {
        for (const auto& edge : it->second) {
            if (edge.final == v && edge.isActive) {
                return &edge;
            }
        }
    }
    return nullptr;
}

double Graph::calculate_path_length(const std::vector<int>& path_nodes) const {
    double length = 0;
    for (size_t i = 0; i < path_nodes.size() - 1; i++) {
        const Edge* edge = get_edge(path_nodes[i], path_nodes[i + 1]);
        if (edge) {
            length += edge->length;
        } else {
            return std::numeric_limits<double>::infinity();
        }
    }
    return length;
}

std::vector<int> Graph::calculate_path_edges(const std::vector<int>& path_nodes) const {
    std::vector<int> edge_ids;
    for (size_t i = 0; i < path_nodes.size() - 1; i++) {
        const Edge* edge = get_edge(path_nodes[i], path_nodes[i + 1]);
        if (edge) {
            edge_ids.push_back(edge->id);
        }
    }
    return edge_ids;
}


PathData Graph::dijkstra_for_yen(int source, int target) const {
    const double INF = std::numeric_limits<double>::infinity();
    std::unordered_map<int, double> dist;
    std::unordered_map<int, int> prev;
    
    // REMOVED O(V) loop
    
    dist[source] = 0;

    using DI = std::pair<double, int>;
    std::priority_queue<DI, std::vector<DI>, std::greater<DI>> pq;
    pq.push({0, source});

    while (!pq.empty()) {
        double current_dist = pq.top().first;
        int u = pq.top().second;
        pq.pop();

        if (u == target) break;
        
        // Use .at() for visited nodes, .count() for unvisited
        if (dist.count(u) && current_dist > dist.at(u)) continue; 

        auto it = adjList.find(u);
        if (it == adjList.end()) continue;

        for (const auto& edge : it->second) {
            if (!edge.isActive) continue;

            int v = edge.final;
            double new_dist = current_dist + edge.length;

            // OPTIMIZED CHECK:
            // Check if v has not been visited OR if we found a shorter path
            if (!dist.count(v) || new_dist < dist.at(v)) { 
                dist[v] = new_dist;
                prev[v] = u;
                pq.push({new_dist, v});
            }
        }
    }

    // This check is now more important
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

    PathData first_path = dijkstra_for_yen(source, target);
    if (first_path.length == std::numeric_limits<double>::infinity()) {
        return {};
    }
    A.push_back(first_path);

    for (int ki = 1; ki < k; ki++) {
        const PathData& prev_path = A[ki - 1];

        for (size_t i = 0; i < prev_path.nodes.size() - 1; i++) {
            int spurNode = prev_path.nodes[i];
            
            std::vector<int> rootPathNodes(prev_path.nodes.begin(), prev_path.nodes.begin() + i + 1);
            std::vector<int> rootPathEdges(prev_path.edge_id.begin(), prev_path.edge_id.begin() + i);

            std::vector<std::pair<int, int>> deactivated_edge_indices;

            for (const auto& path : A) {
                if (path.nodes.size() > i + 1 &&
                    std::equal(rootPathNodes.begin(), rootPathNodes.end(), path.nodes.begin())) {
                    
                    int next_node = path.nodes[i + 1];
                    
                    auto it = adjList.find(spurNode);
                    if (it != adjList.end()) {
                        for (size_t adj_idx = 0; adj_idx < it->second.size(); ++adj_idx) {
                            if (it->second[adj_idx].final == next_node && it->second[adj_idx].isActive) {
                                it->second[adj_idx].isActive = false; // Deactivate
                                deactivated_edge_indices.push_back({spurNode, adj_idx});
                                break;
                            }
                        }
                    }
                }
            }
            
            PathData spur_path = dijkstra_for_yen(spurNode, target);

            for (auto& p : deactivated_edge_indices) {
                adjList[p.first][p.second].isActive = true;
            }

            if (spur_path.length != std::numeric_limits<double>::infinity()) {
                std::vector<int> total_path_nodes = rootPathNodes;
                total_path_nodes.insert(total_path_nodes.end(),
                                          spur_path.nodes.begin() + 1,
                                          spur_path.nodes.end());
                
                double total_length = calculate_path_length(total_path_nodes);
                std::vector<int> total_edge_ids = calculate_path_edges(total_path_nodes);
                
                PathData candidate_path = {total_path_nodes, total_edge_ids, total_length};

                if (!path_list_contains(A, candidate_path) && B_nodes.find(candidate_path.nodes) == B_nodes.end()) {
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
    // If we have k or fewer candidates, just return them all.
    if (candidate_paths.size() <= (size_t)k) return candidate_paths;

    std::vector<PathData> selected;
    selected.push_back(candidate_paths[0]); // Always select the shortest path first

    // This struct will hold the state of each candidate in the priority queue
    struct CandidateInfo {
        int index;              // Index into candidate_paths
        double dist_penalty;    // Pre-calculated distance penalty
        double overlap_count;   // How many *selected* paths it overlaps with
        double current_score;   // The final score used for ranking

        // Comparator for std::set (to make it a min-priority-queue)
        bool operator<(const CandidateInfo& other) const {
            if (current_score != other.current_score) {
                return current_score < other.current_score;
            }
            return index < other.index; // Stable tie-breaker
        }
    };

    // Use std::set as a priority queue that allows O(log n) updates (erase + insert)
    std::set<CandidateInfo> pq;
    
    // This vector stores the up-to-date info for all candidates,
    // allowing us to find the "old" entry in the set before an update.
    std::vector<CandidateInfo> candidate_info_lookup(candidate_paths.size());

    const PathData& s0 = selected[0]; // The first selected path (shortest)

    // 1. Initialize all candidates (j=1 to K_c-1)
    for (size_t j = 1; j < candidate_paths.size(); ++j) {
        const PathData& candidate = candidate_paths[j];
        
        // Pre-calculate the static distance penalty
        double dist_pen = (candidate.length - shortest_length) / shortest_length / 100.0 + 0.1;
        double overlap_count = 0;
        
        // Calculate initial overlap against the *only* selected path (s0)
        if (calculate_edge_overlap(candidate.edge_id, s0.edge_id) > overlap_threshold) {
            overlap_count = 1.0;
        }

        // Calculate the initial score
        // (Using the logic from the previous answer: score = overlap * distance)
        double score = (overlap_count > 0) ? (overlap_count * dist_pen) : dist_pen;
        
        CandidateInfo info = {static_cast<int>(j), dist_pen, overlap_count, score};
        
        candidate_info_lookup[j] = info; // Store for later lookup
        pq.insert(info);                   // Add to priority queue
    }

    // 2. Loop to find the next k-1 best paths
    for (int i = 1; i < k && !pq.empty(); i++) {
        
        // 3. Get the best candidate (lowest score) from the priority queue
        auto it_best = pq.begin();
        int best_index = it_best->index;
        
        // Add its path to the final 'selected' list
        const PathData& new_selected_path = candidate_paths[best_index];
        selected.push_back(new_selected_path);
        
        // Remove it from the priority queue and our lookup vector
        pq.erase(it_best); // O(log K_c)
        candidate_info_lookup[best_index].index = -1; // Mark as used

        
        // 4. Update the scores of all *remaining* candidates in the pq
        // We must iterate over a copy, as we are modifying the set.
        std::vector<CandidateInfo> candidates_to_update;
        for(const auto& info : pq) {
            candidates_to_update.push_back(info);
        }
        
        for (const auto& old_info : candidates_to_update) {
            const PathData& candidate_to_check = candidate_paths[old_info.index];
            
            // Check overlap only against the *newly added* path
            if (calculate_edge_overlap(candidate_to_check.edge_id, new_selected_path.edge_id) > overlap_threshold) {
                
                // This candidate's score is now outdated. We must update it.
                
                // First, remove the old entry from the pq
                pq.erase(old_info); // O(log K_c)
                
                // Create the new entry with the updated overlap count and score
                CandidateInfo new_info = old_info;
                new_info.overlap_count += 1.0;
                new_info.current_score = new_info.overlap_count * new_info.dist_penalty;
                
                // Re-insert into pq, which places it at its new rank
                pq.insert(new_info); // O(log K_c)
                
                // Update our master info list as well
                candidate_info_lookup[new_info.index] = new_info;
            }
        }
    }

    return selected;
}

Graph::Graph(const json& graphdata) {
    this->numnodes = graphdata["meta"]["nodes"];
    this->nodes.resize(this->numnodes);
    for (auto& jsonnode : graphdata["nodes"]) {
        Node N;
        N.id = jsonnode["id"];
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

    PathData shortest_path = dijkstra_for_yen(source, destination);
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

double Graph::euclidean_dist(int node_id_a, int node_id_b) const {
    if (node_id_a < 0 || node_id_a >= numnodes || node_id_b < 0 || node_id_b >= numnodes) {
        return std::numeric_limits<double>::infinity();
    }

    const Node& a = nodes[node_id_a];
    const Node& b = nodes[node_id_b];

    const double R = 6371000.0;
    const double DEG_TO_RAD = M_PI / 180.0;

    double lat_a_rad = a.latitude * DEG_TO_RAD;
    double lat_b_rad = b.latitude * DEG_TO_RAD;
    double lon_a_rad = a.longitude * DEG_TO_RAD;
    double lon_b_rad = b.longitude * DEG_TO_RAD;

    double delta_lon = lon_b_rad - lon_a_rad;
    double delta_lat = lat_b_rad - lat_a_rad;

    double x = delta_lon * std::cos((lat_a_rad + lat_b_rad) / 2.0);
    double y = delta_lat;

    return std::hypot(x, y) * R;
}

void Graph::select_landmarks(int k) {
    landmarks.clear();
    if (numnodes == 0 || k == 0) return;

    std::vector<bool> selected(numnodes, false);
    std::random_device rd;
    std::mt19937 gen(rd());
    std::uniform_int_distribution<> dis(0, numnodes - 1);

    int first_landmark = dis(gen);
    landmarks.push_back(first_landmark);
    selected[first_landmark] = true;

    for (int i = 1; i < k; ++i) {
        double max_min_dist = -1.0;
        int best_candidate = -1;

        for (int j = 0; j < std::min(100, numnodes); ++j) {
            int candidate = dis(gen);
            if (selected[candidate]) continue;

            double min_dist_to_landmarks = std::numeric_limits<double>::max();
            for (int landmark : landmarks) {
                double dist = euclidean_dist(candidate, landmark);
                min_dist_to_landmarks = std::min(min_dist_to_landmarks, dist);
            }

            if (min_dist_to_landmarks > max_min_dist) {
                max_min_dist = min_dist_to_landmarks;
                best_candidate = candidate;
            }
        }

        if (best_candidate != -1) {
            landmarks.push_back(best_candidate);
            selected[best_candidate] = true;
        }
    }
}

std::vector<double> Graph::run_landmark_dijkstra(int start_node, bool reverse) const {
    std::vector<double> dist(numnodes, std::numeric_limits<double>::infinity());
    dist[start_node] = 0;

    using PQ = std::pair<double, int>;
    std::priority_queue<PQ, std::vector<PQ>, std::greater<PQ>> pq;
    pq.push({0.0, start_node});

    const std::unordered_map<int, std::vector<Edge>>* list_to_use_ptr;
    if (reverse) {
        list_to_use_ptr = &revAdjList;
    } else {
        list_to_use_ptr = &adjList;
    }
    const auto& list_to_use = *list_to_use_ptr;

    while (!pq.empty()) {
        double d = pq.top().first;
        int u = pq.top().second;
        pq.pop();

        if (d > dist[u]) continue;

        auto it = list_to_use.find(u);
        if (it == list_to_use.end()) continue;

        for (const Edge& e : it->second) {
            if (!e.isActive) continue;

            int v = e.final;
            double weight = e.length;

            if (dist[u] + weight < dist[v]) {
                dist[v] = dist[u] + weight;
                pq.push({dist[v], v});
            }
        }
    }
    return dist;
}

void Graph::preprocess() {
    int num = std::min(20, numnodes);
    select_landmarks(num);

    dist_from_landmark.clear();
    dist_to_landmark.clear();

    for (int L : landmarks) {
        dist_from_landmark.push_back(run_landmark_dijkstra(L, false));
        dist_to_landmark.push_back(run_landmark_dijkstra(L, true));
    }
}

double Graph::alt_heuristic(int u, int t) const {
    double h = 0.0;
    if (landmarks.empty() || u < 0 || u >= numnodes || t < 0 || t >= numnodes) {
        return euclidean_dist(u, t);
    }

    for (size_t i = 0; i < landmarks.size(); ++i) {
        double from_L = std::abs(dist_from_landmark[i][u] - dist_from_landmark[i][t]);
        double to_L = std::abs(dist_to_landmark[i][t] - dist_to_landmark[i][u]);
        h = std::max(h, std::max(from_L, to_L));
    }
    return h;
}


json Graph::approx_shortest_path(const json& query) {
    json output;
    output["id"] = query["id"];
    output["distances"] = json::array();

    const auto& queries = query["queries"];
    const double time_budget_ms = query["time_budget_ms"];
    const double error_pct = query["acceptable_error_pct"];

    const double W = 1.0 + (error_pct / 100.0);

    auto start_time = std::chrono::high_resolution_clock::now();
    std::vector<double> gscore(numnodes, std::numeric_limits<double>::infinity());

    using DI = std::pair<double, int>;
    std::priority_queue<DI, std::vector<DI>, std::greater<DI>> pq;

    std::vector<int> visited_in_query;

    for (const auto& q : queries) {

        auto curr_time = std::chrono::high_resolution_clock::now();
        double elapsed_ms = std::chrono::duration<double, std::milli>(curr_time - start_time).count();
        if (elapsed_ms > time_budget_ms) {
            break;
        }
        int source = q["source"];
        int target = q["target"];

        double found_dist = std::numeric_limits<double>::infinity();
        if (source < 0 || source >= numnodes || target < 0 || target >= numnodes) {
            found_dist = std::numeric_limits<double>::infinity();
        } else if (source == target) {
            found_dist = 0.0;
        } else {
            gscore[source] = 0.0;
            pq.push({W * alt_heuristic(source, target), source});
            visited_in_query.push_back(source);

            while (!pq.empty()) {
                auto u = pq.top().second;
                double gp = pq.top().first;
                pq.pop();

                double gu = gscore[u];

                if (gp > gu + W * alt_heuristic(u, target)) {
                    continue;
                }
                if (u == target) {
                    found_dist = gu;
                    break;
                }
                if (!adjList.count(u)) {
                    continue;
                }
                for (const auto& e : adjList.at(u)) {
                    if (!e.isActive) {
                        continue;
                    }
                    int v = e.final;
                    double weight = e.length;

                    if (gu + weight < gscore[v]) {
                        if (gscore[v] == std::numeric_limits<double>::infinity()) {
                            visited_in_query.push_back(v);
                        }
                        gscore[v] = gu + weight;
                        double fv = gscore[v] + W * alt_heuristic(v, target);
                        pq.push({fv, v});

                    }
                }

            }
        }
        output["distances"].push_back({
            {"source", source},
            {"target", target},
            {"approx_shortest_distance", found_dist}
        });
        while (!pq.empty()) pq.pop();

        for (int node_id : visited_in_query) {
            gscore[node_id] = std::numeric_limits<double>::infinity();
        }
        visited_in_query.clear();
    }
    return output;

}