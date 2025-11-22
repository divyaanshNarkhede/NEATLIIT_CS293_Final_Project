#include "Graph.hpp"

PathData KShortestPathsHeuristic::dijkstra(int source,int target,
                         const std::unordered_map<int,double>& penalty_map,
                         const std::set<int>& forbidden_nodes) const {
    
    if (source<0 || source>=graph.numnodes || target<0 || target>=graph.numnodes)
        return {{},{},std::numeric_limits<double>::infinity()};
    
    if (forbidden_nodes.count(source) || forbidden_nodes.count(target))
        return {{},{},std::numeric_limits<double>::infinity()};

    const double INF=std::numeric_limits<double>::infinity();
    
    std::vector<double> dist(graph.numnodes,INF);
    std::vector<int> prev_node(graph.numnodes,-1);
    std::vector<int> prev_edge(graph.numnodes,-1); 
    
    dist[source]=0;

    using DI=std::pair<double,int>;
    std::priority_queue<DI,std::vector<DI>,std::greater<DI>> pq;
    pq.push({0,source});

    while(!pq.empty()) {
        double d=pq.top().first;
        int u=pq.top().second;
        pq.pop();

        if (d>dist[u]) continue;
        if (u==target) break;

        auto it=graph.adjList.find(u);
        if (it==graph.adjList.end()) continue;

        for (const Edge& edge:it->second) {
            if (forbidden_nodes.count(edge.final)) continue;

            double weight=edge.length;
            auto p_it=penalty_map.find(edge.id);
            if (p_it!=penalty_map.end()) weight*=p_it->second;

            double new_dist=d+weight;

            if (new_dist<dist[edge.final]) {
                dist[edge.final]=new_dist;
                prev_node[edge.final]=u;
                prev_edge[edge.final]=edge.id;
                pq.push({new_dist,edge.final});
            }
        }
    }

    if (dist[target]==INF) return {{},{},INF};

    std::vector<int> reverse_nodes;
    std::vector<int> reverse_edges;
    double true_length=0.0;

    int curr=target;
    while(curr!=source) {
        reverse_nodes.push_back(curr);
        int eid=prev_edge[curr];
        reverse_edges.push_back(eid);
        
        int parent=prev_node[curr];
        if (parent!=-1) {
            bool found=false;
            auto parent_it=graph.adjList.find(parent);
            if (parent_it!=graph.adjList.end()) {
                for(const auto& e:parent_it->second) {
                    if (e.id==eid) {
                        true_length+=e.length;
                        found=true;
                        break;
                    }
                }
            }
            if (!found) return {{},{},INF};
        }
        curr=parent;
    }
    reverse_nodes.push_back(source);

    std::vector<int> path_nodes(reverse_nodes.rbegin(),reverse_nodes.rend());
    std::vector<int> path_edges(reverse_edges.rbegin(),reverse_edges.rend());

    return {path_nodes,path_edges,true_length};
}

std::vector<PathData> KShortestPathsHeuristic::iterative_penalty_method(int source,int target,int k) {
    std::vector<PathData> candidates;
    std::unordered_map<int,double> penalty_map;
    PathHash hasher;
    std::unordered_set<size_t> seen_hashes;

    const double PENALTY_MULTIPLIER=1.20;
    const int MAX_CANDIDATES=std::max(k*3,10);

    PathData sp=dijkstra(source,target,penalty_map,{});
    if (sp.length==std::numeric_limits<double>::infinity()) return {};
    
    candidates.push_back(sp);
    seen_hashes.insert(hasher(sp.nodes));

    int consecutive_duplicates=0;
    for (int i=0;i<MAX_CANDIDATES && consecutive_duplicates<5;++i) {
        const PathData& last_path=candidates.back();
        for (int eid:last_path.edge_id) {
            double current_p=penalty_map.count(eid)?penalty_map[eid]:1.0;
            penalty_map[eid]=current_p*PENALTY_MULTIPLIER;
        }

        PathData next_path=dijkstra(source,target,penalty_map,{});
        if (next_path.length==std::numeric_limits<double>::infinity()) break;

        size_t h=hasher(next_path.nodes);
        if (!seen_hashes.count(h)) {
            candidates.push_back(next_path);
            seen_hashes.insert(h);
            consecutive_duplicates=0;
        } else {
            consecutive_duplicates++;
            for (int eid:last_path.edge_id) penalty_map[eid]*=1.5;
        }
    }
    return candidates;
}

double KShortestPathsHeuristic::calculate_edge_overlap(const std::vector<int>& edges1,const std::vector<int>& edges2) const {
    if (edges1.empty() || edges2.empty()) return 0.0;
    
    std::unordered_set<int> set2(edges2.begin(),edges2.end());
    int common_edges=0;
    for (int edge_id:edges1)
        if (set2.count(edge_id)) common_edges++;

    return (double(common_edges)*100.0)/edges1.size();
}

std::vector<PathData> KShortestPathsHeuristic::select_paths_with_heuristic(
    const std::vector<PathData>& candidate_paths,
    int k,double overlap_threshold,double shortest_length) const {

    if (candidate_paths.empty()) return {};
    if (candidate_paths.size()<=(size_t)k) return candidate_paths;

    size_t n=candidate_paths.size();
    std::vector<std::vector<double>> overlap_matrix(n,std::vector<double>(n,0.0));
    
    for(size_t i=0;i<n;++i)
        for(size_t j=i+1;j<n;++j) {
            double ov=calculate_edge_overlap(candidate_paths[i].edge_id,candidate_paths[j].edge_id);
            overlap_matrix[i][j]=ov;
            overlap_matrix[j][i]=ov;
        }

    std::vector<PathData> selected;
    std::vector<int> selected_indices;
    
    selected.push_back(candidate_paths[0]);
    selected_indices.push_back(0);

    while(selected.size()<(size_t)k) {
        double min_system_penalty=std::numeric_limits<double>::max();
        int best_idx=-1;

        for (size_t i=1;i<n;++i) {
            bool used=false;
            for(int idx:selected_indices)
                if ((int)i==idx) { used=true; break; }
            if (used) continue;

            std::vector<int> test_indices=selected_indices;
            test_indices.push_back(i);
            
            double current_total_penalty=0.0;
            for (int p_idx:test_indices) {
                double overlap_count=0;
                for (int q_idx:test_indices) {
                    if (p_idx==q_idx) continue;
                    if (overlap_matrix[p_idx][q_idx]>overlap_threshold) overlap_count+=1.0;
                }

                double len=candidate_paths[p_idx].length;
                double pct_diff=(len-shortest_length)/shortest_length*100.0;
                double dist_penalty=(pct_diff/100.0)+0.1;

                current_total_penalty+=overlap_count*dist_penalty;
            }

            if (current_total_penalty<min_system_penalty) {
                min_system_penalty=current_total_penalty;
                best_idx=i;
            }
        }

        if (best_idx!=-1) {
            selected.push_back(candidate_paths[best_idx]);
            selected_indices.push_back(best_idx);
        } else break;
    }
    return selected;
}

json KShortestPathsHeuristic::k_shortest_paths_heuristic(const json& query) {
    int source=query.value("source",-1);
    int destination=query.value("target",-1);
    int k=query.value("k",3);
    double overlap_threshold=query.value("overlap_threshold",60.0);

    json output;
    output["id"]=query["id"];
    output["paths"]=json::array();

    if (source==-1 || destination==-1 || k<=0) {
        output["error"]="Invalid input parameters";
        return output;
    }

    std::vector<PathData> candidates=iterative_penalty_method(source,destination,k);
    if (candidates.empty()) {
        output["error"]="No paths found between source and target";
        return output;
    }

    double true_shortest_len=candidates[0].length;
    std::vector<PathData> final_paths=
        select_paths_with_heuristic(candidates,k,overlap_threshold,true_shortest_len);

    for (const auto& p:final_paths) {
        output["paths"].push_back({
            {"path",p.nodes},
            {"length",std::round(p.length*1000.0)/1000.0}
        });
    }

    return output;
}

json Graph::k_shortest_paths_heuristic(const json& query) {
    KShortestPathsHeuristic solver(*this);
    return solver.k_shortest_paths_heuristic(query);
}
