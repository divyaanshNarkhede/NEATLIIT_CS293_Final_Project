#include "Graph.hpp"


struct PathData{
    std::vector<int> nodes;
    std::vector<int> edge_id;
    double length;
};

Graph::Graph(const json& graphdata){
    this->numnodes=graphdata["meta"]["nodes"];
    this->nodes.resize(this->numnodes);
    for(auto& jsonnode:graphdata["nodes"]){
        Node N;
        N.id=jsonnode["id"];
        N.latitude=jsonnode["lat"];
        N.longitude=jsonnode["lon"];
        if(jsonnode.contains("pois")){
            for(auto& poi:jsonnode["pois"]){
                N.pois.push_back(poi);
            }
        }
        
        this->nodes[N.id]=N;
    }
    for(auto& jsonedge:graphdata["edges"]){
        Edge E;
        E.id=jsonedge["id"];
        E.initial=jsonedge["u"];
        E.final=jsonedge["v"];
        E.length=jsonedge["length"];
        E.averagetime=jsonedge["average_time"];
        E.oneway=jsonedge["oneway"];
        E.roadtype=jsonedge["road_type"];
        if(jsonedge.contains("speed_profile")){
            E.speedprofile.clear();
            for(auto& speed:jsonedge["speed_profile"]){
                E.speedprofile.push_back(speed);
            }
        }
        this->adjList[E.initial].push_back(E);
        this->Edgelook[E.id].push_back({E.initial,this->adjList[E.initial].size()-1});

        Edge fwd_rev = E;
        fwd_rev.initial = E.final;
        fwd_rev.final = E.initial;
        this->revAdjList[fwd_rev.initial].push_back(fwd_rev);

        if(!E.oneway){
            Edge backward =E;
            backward.initial=E.final;
            backward.final=E.initial;

            this->adjList[backward.initial].push_back(backward);
            this->Edgelook[E.id].push_back({backward.initial,this->adjList[backward.initial].size()-1})  ;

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

    const double INF = std::numeric_limits<double>::infinity();

    std::vector<PathData> found_paths;
    std::unordered_map<int, int> edge_usage_count;

    int max_iterations = std::min(200, std::max(20, k * 8)); 

    for (int iter = 0; iter < max_iterations; ++iter) {
        std::vector<double> dist(numnodes, INF);
        std::vector<int> parent_node(numnodes, -1);
        std::vector<int> parent_edge_idx(numnodes, -1);

        using DI = std::pair<double, int>;
        std::priority_queue<DI, std::vector<DI>, std::greater<DI>> pq;
        dist[source] = 0.0;
        pq.push({0.0, source});

        bool apply_penalty = (iter != 0);

        while (!pq.empty()) {
            auto pr = pq.top(); pq.pop();
            double d = pr.first;
            int u = pr.second;
            if (d > dist[u]) continue;
            auto it = adjList.find(u);
            if (it == adjList.end()) continue;
            const auto &neighbors = it->second;

            for (int ei = 0; ei < (int)neighbors.size(); ++ei) {
                const Edge &e = neighbors[ei];
                if (!e.isActive) continue;

                double penalty = 1.0;
                if (apply_penalty) {
                    int usage = 0;
                    auto ut = edge_usage_count.find(e.id);
                    if (ut != edge_usage_count.end()) usage = ut->second;
                    penalty = 1.0 + 0.2 * static_cast<double>(usage);
                }
                double nd = d + e.length * penalty;
                if (nd < dist[e.final]) {
                    dist[e.final] = nd;
                    parent_node[e.final] = u;
                    parent_edge_idx[e.final] = ei;
                    pq.push({nd, e.final});
                }
            }
        }

        if (!std::isfinite(dist[destination])) {
            if (iter == 0) {
                output["possible"] = false;
                return output;
            } else {
                break;
            }
        }

        PathData path;
        double total_len = 0.0;
        int cur = destination;
        while (cur != -1) {
            path.nodes.push_back(cur);
            int p = parent_node[cur];
            if (p != -1) {
                int eidx = parent_edge_idx[cur];
                if (eidx >= 0 && eidx < (int)adjList[p].size()) {
                    const Edge &edge = adjList[p][eidx];
                    path.edge_id.push_back(edge.id);
                    total_len += edge.length;
                }
            }
            cur = p;
        }
        std::reverse(path.nodes.begin(), path.nodes.end());
        std::reverse(path.edge_id.begin(), path.edge_id.end());
        path.length = total_len;

        bool dup = false;
        for (const auto &fp : found_paths) {
            if (fp.nodes == path.nodes) { dup = true; break; }
        }
        if (dup) continue;

        for (int e : path.edge_id) edge_usage_count[e] += 1;
        found_paths.push_back(path);

        if ((int)found_paths.size() >= std::max(k * 5, 50)) break;
    }

    if (found_paths.empty()) {
        output["possible"] = false;
        return output;
    }

    std::sort(found_paths.begin(), found_paths.end(), [](const PathData &a, const PathData &b) {
        return a.length < b.length;
    });

    std::vector<PathData> selected;
    selected.reserve(k);
    for (const auto &cand : found_paths) {
        if (selected.empty()) {
            selected.push_back(cand);
            if ((int)selected.size() >= k) break;
            continue;
        }
        bool too_similar = false;
        for (const auto &sel : selected) {
            double overlap = edge_overlap_ratio(cand.edge_id, sel.edge_id);
            if (overlap > overlap_threshold) { too_similar = true; break; }
        }
        if (!too_similar) selected.push_back(cand);
        if ((int)selected.size() >= k) break;
    }

    double relaxed = overlap_threshold;
    int relax_steps = 0;
    while ((int)selected.size() < k && relax_steps < 5) {
        relaxed += 10.0;
        for (const auto &cand : found_paths) {
            bool already = false;
            for (const auto &s : selected) if (s.nodes == cand.nodes) { already = true; break; }
            if (already) continue;
            
            bool too_similar = false;
            for (const auto &sel : selected) {
                double overlap = edge_overlap_ratio(cand.edge_id, sel.edge_id);
                if (overlap > relaxed) { too_similar = true; break; }
            }
            if (!too_similar) selected.push_back(cand);
            if ((int)selected.size() >= k) break;
        }
        relax_steps++;
    }

    std::sort(selected.begin(), selected.end(), [](const PathData &a, const PathData &b) {
        return a.length < b.length;
    });

    for (const auto &p : selected) {
        output["paths"].push_back({
            {"path", p.nodes},
            {"length", std::round(p.length * 1000.0) / 1000.0}
        });
    }
    output["possible"] = !selected.empty();
    return output;
}


double Graph::euclidean_dist(int node_id_a, int node_id_b) const{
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
    
   std::vector<bool>selected(numnodes,false);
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
        double d=pq.top().first;
        int u=pq.top().second;
        pq.pop();

        if (d>dist[u]) continue;
        
        auto it=list_to_use.find(u);
        if (it==list_to_use.end()) continue;

        for (const Edge& e : it->second) {
            if(!e.isActive) continue;
            
            int v=e.final;
            double weight=e.length;

            if (dist[u]+weight < dist[v]) {
                dist[v] = dist[u]+weight;
                pq.push({dist[v],v});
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

static double edge_overlap_ratio(const std::vector<int>& edges1, const std::vector<int>& edges2) {
    if (edges1.empty() || edges2.empty()) return 0.0;
    std::unordered_set<int> s1(edges1.begin(), edges1.end());
    std::unordered_set<int> s2(edges2.begin(), edges2.end());
    int common = 0;
    for (int e : s1) if (s2.count(e)) ++common;
    double denom = std::min(s1.size(), s2.size());
    if (denom == 0) return 0.0;
    return 100.0 * static_cast<double>(common) / static_cast<double>(denom);
}

json Graph::approx_shortest_path(const json& query) {
    json output;
    output["id"]=query["id"];
    output["distances"]=json::array();

    const auto& queries = query["queries"];
    const double time_budget_ms = query["time_budget_ms"];
    const double error_pct = query["acceptable_error_pct"];

    const double W = 1.0 + (error_pct / 100.0);

    auto start_time = std::chrono::high_resolution_clock::now();
    std::vector<double>gscore(numnodes, std::numeric_limits<double>::infinity());

    using DI=std::pair<double,int>;
    std::priority_queue<DI,std::vector<DI>,std::greater<DI>> pq;

    std::vector<int>visited_in_query;

    for (const auto& q : queries) {
       
        auto curr_time = std::chrono::high_resolution_clock::now();
        double elapsed_ms = std::chrono::duration<double, std::milli>(curr_time - start_time).count();
        if (elapsed_ms > time_budget_ms) {
            break;
        }
        int source = q["source"];
        int target = q["target"];

        double found_dist=std::numeric_limits<double>::infinity();
        if (source < 0 || source >= numnodes || target < 0 || target >= numnodes) {
            found_dist = std::numeric_limits<double>::infinity();
        } 
        else if (source == target) {
            found_dist = 0.0;
        } 
        else {
            gscore[source] = 0.0;
            pq.push({W*alt_heuristic(source, target), source});
            visited_in_query.push_back(source);

            while(!pq.empty()) {
                auto u = pq.top().second;
                double gp=pq.top().first;
                pq.pop();

                double gu = gscore[u];

                if(gp>gu + W*alt_heuristic(u, target)) {
                    continue;
                }
                if (u == target) {
                    found_dist = gu;
                    break;
                }
                if(!adjList.count(u)){
                    continue;
                }
                for (const auto& e : adjList.at(u)) {
                    if (!e.isActive) {
                        continue;
                    }
                    int v = e.final;
                    double weight = e.length;

                    if (gu + weight < gscore[v]) {
                        if(gscore[v]==std::numeric_limits<double>::infinity()){
                            visited_in_query.push_back(v);
                        }
                        gscore[v] = gu + weight;
                        double fv=gscore[v] + W*alt_heuristic(v, target);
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


