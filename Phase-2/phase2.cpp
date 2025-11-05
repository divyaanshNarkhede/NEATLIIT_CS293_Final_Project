#include "Graph.hpp"


struct PathData{
    std::vector<int> nodes;
    std::vector<int> edge_ids;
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

json Graph::kshortestpaths_heuristic(const json& query){
    int source=query["source"];
    int destination=query["target"];
    int k=query["k"];

    double overlap_threshold = 0.0;
    if (query.contains("overlap_threshold") && query["overlap_threshold"].is_number()) {
        overlap_threshold = query["overlap_threshold"].get<double>();
    }

    json output;
    output["id"]=query["id"];
    output["paths"]=json::array();

    // std::vector<int> forbiddenindex;
    // std::vector<std::string> forbiddenroads;
    // if(query.contains("constraints")){
    //     const json& constraints=query["constraints"];
    //     if(constraints.contains("forbidden_nodes")){
    //         for(auto h:constraints["forbidden_nodes"]){
    //             forbiddenindex.push_back(h);
    //         }
    //     }
    //     if(constraints.contains("forbidden_road_types")){
    //         for(auto h:constraints["forbidden_road_types"]){
    //             forbiddenroads.push_back(h);
    //         }
    //     }
    // }

    // if(k<=0 || containsforbidden(forbiddenindex,source) || containsforbidden(forbiddenindex,destination)){
    //     output["possible"]=false;
    //     return output;
    // }

    if(k<=0){
        output["possible"]=false;
        return output;
    }

    std::unordered_map<int,int> edge_usage_count;

    double best_path_length=-1.0;
    std::set<int> best_path_edge_ids;
    std::vector<PathData> found_paths;
    
    for(int i=0;i<k;i++){
        std::vector<double> dist(numnodes,1e9);
        std::vector<int> parent_node(numnodes,-1);
        std::vector<int> parent_edge_index(numnodes,std::numeric_limits<int>::max());

        using DI=std::pair<double,int>;
        std::priority_queue<DI,std::vector<DI>,std::greater<DI>> pq;

        dist[source]=0.0;
        pq.push({0.0,source});

        while(!pq.empty()){
            auto p=pq.top();
            pq.pop();
            double d=p.first;
            int node=p.second;

            if(d>dist[node]){
                continue;
            }
            for(int edge_idx=0;edge_idx<adjList[node].size();edge_idx++){

                const Edge& e=adjList[node][edge_idx];

                if(!e.isActive){
                    continue;
                }
                // if(containsforbidden(forbiddenindex,e.final)){
                //     continue;
                // }
                // if(containsforbiddenroad(forbiddenroads,e.roadtype)){
                //     continue;
                // }

                int usage=0;
                if(edge_usage_count.count(e.id)) {
                    usage=edge_usage_count[e.id];
                }
                double cost=e.length*(1.0+usage);

                if(dist[node]+cost<dist[e.final]){
                    dist[e.final]=dist[node]+cost;
                    parent_node[e.final]=node;
                    parent_edge_index[e.final]=edge_idx;
                    pq.push({dist[e.final],e.final});
                }
            }
        }

        if(parent_node[destination]==-1){
            break;
        }

        PathData current_path;
        double current_path_length=0.0;
        int curr=destination;

        while(curr!=-1){
            current_path.nodes.push_back(curr);
            int parent=parent_node[curr];
            if(parent!=-1){
                int edge_idx=parent_edge_index[curr];
                if(edge_idx!=std::numeric_limits<int>::max()){
                    const Edge& edge=adjList[parent][edge_idx];
                    current_path_length+=edge.length;
                    current_path.edge_ids.push_back(edge.id);
                }
            }
            curr=parent;
        }
        std::reverse(current_path.nodes.begin(),current_path.nodes.end());
        std::reverse(current_path.edge_ids.begin(),current_path.edge_ids.end());

        current_path.length=current_path_length;
        found_paths.push_back(current_path);

        for(int edge_id:current_path.edge_ids){
            edge_usage_count[edge_id]++;
        }

        if(i==0){
            best_path_length=current_path.length;
            best_path_edge_ids.insert(current_path.edge_ids.begin(),current_path.edge_ids.end());
        }
    }

    std::sort(found_paths.begin(), found_paths.end(), [](const PathData& a, const PathData& b) {
        return a.length < b.length;
    });

    for(const auto& path_data:found_paths){
        json path_json;
        path_json["path"]=json::array();
        for(auto node:path_data.nodes){
            path_json["path"].push_back(node);
        }
        path_json["length"]=path_data.length;

        // double dist_penalty=0.0;
        // if(best_path_length>1e-6){
        //     dist_penalty=(path_data.length-best_path_length)/best_path_length;
        // }

        // int overlap_count=0;
        // std::set<int> unique_path_edges(path_data.edge_ids.begin(),path_data.edge_ids.end());
        // for(int edge_id:unique_path_edges){
        //     if(best_path_edge_ids.count(edge_id)){
        //         overlap_count++;
        //     }
        // }
        // double overlap_penalty=0.0;
        // if(!best_path_edge_ids.empty()){
        //     overlap_penalty=static_cast<double>(overlap_count)/best_path_edge_ids.size();
        // }

        // double final_penalty=(dist_weight*dist_penalty)+(overlap_weight*overlap_penalty);
        // path_json["penalty"]=final_penalty;

        output["paths"].push_back(path_json);
    }

    output["possible"]=!found_paths.empty();
    return output;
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


