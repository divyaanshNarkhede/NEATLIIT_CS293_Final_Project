#include "Graph.hpp"

json Graph::approx_shortest_path(const json& query) {
    ApproxShortestPath solver(*this);
    return solver.compute(query);
}

ApproxShortestPath::ApproxShortestPath(Graph& G):graph(G) {
    visited.resize(graph.numnodes,0);
    visited_token=0;
    g_score.resize(graph.numnodes,std::numeric_limits<double>::infinity());
}

json ApproxShortestPath::compute(const json& query) {
    json result;
    result["id"]=query.value("id",0);
    result["distances"]=json::array();

    int N=graph.numnodes;
    long long time_budget_ms=query.value("time_budget_ms",100);
    auto start_time=std::chrono::high_resolution_clock::now();
    
    const double INF=std::numeric_limits<double>::infinity();

    bool force_exact=(N<=2500);
    double epsilon=force_exact?1.0:1.15;
    int max_expanded_nodes=force_exact?N:std::max(2000,N/5);

    if (query.contains("queries")) {
        for (const auto& q:query["queries"]) {
            
            auto now=std::chrono::high_resolution_clock::now();
            long long elapsed=std::chrono::duration_cast<std::chrono::milliseconds>(now-start_time).count();
            if (elapsed>time_budget_ms*0.92) break;

            int source=q.value("source",-1);
            int target=q.value("target",-1);

            if (source<0 || source>=N || target<0 || target>=N) continue;
            if (source==target) {
                result["distances"].push_back({{"source",source},{"target",target},{"approx_shortest_distance",0.0}});
                continue;
            }

            visited_token++;
            touched_nodes.clear();

            double best_upper_bound=INF;
            double max_lower_bound=0.0;

            if (!force_exact) {
                for (size_t i=0;i<graph.landmarks.size();++i) {
                    double d_u_L=graph.dist_to_landmark[i][source];
                    double d_L_t=graph.dist_from_landmark[i][target];
                    double d_L_u=graph.dist_from_landmark[i][source];
                    double d_t_L=graph.dist_to_landmark[i][target];

                    if (d_u_L!=INF && d_L_t!=INF) {
                        double via=d_u_L+d_L_t;
                        if (via<best_upper_bound) best_upper_bound=via;
                    }

                    if (d_u_L!=INF && d_t_L!=INF) max_lower_bound=std::max(max_lower_bound,d_u_L-d_t_L);
                    if (d_L_u!=INF && d_L_t!=INF) max_lower_bound=std::max(max_lower_bound,d_L_t-d_L_u);
                }
            }

            using PDI=std::pair<double,int>;
            std::priority_queue<PDI,std::vector<PDI>,std::greater<PDI>> pq;

            g_score[source]=0.0;
            touched_nodes.push_back(source);
            pq.push({max_lower_bound*epsilon,source});

            double final_dist=-1.0;
            int nodes_expanded=0;
            bool path_found=false;
            bool node_limit_reached=false;

            while(!pq.empty()) {
                if (nodes_expanded%1000==0) {
                    auto curr=std::chrono::high_resolution_clock::now();
                    if (std::chrono::duration_cast<std::chrono::milliseconds>(curr-start_time).count()>=time_budget_ms*0.98) {
                        node_limit_reached=true;
                        break;
                    }
                }

                // double f_val=pq.top().first;
                int u=pq.top().second;
                pq.pop();

                if (u==target) {
                    final_dist=g_score[target];
                    path_found=true;
                    break;
                }

                if (visited[u]==visited_token) continue;
                visited[u]=visited_token;
                
                nodes_expanded++;
                if (nodes_expanded>max_expanded_nodes) {
                    node_limit_reached=true;
                    break;
                }

                if (graph.adjList.count(u)) {
                    for (const auto& edge:graph.adjList.at(u)) {
                        if (!edge.isActive) continue;

                        int v=edge.final;
                        double weight=edge.length;
                        double tentative_g=g_score[u]+weight;

                        if (tentative_g<g_score[v]) {
                            if (g_score[v]==INF) touched_nodes.push_back(v);
                            
                            g_score[v]=tentative_g;
                            
                            double h=0;
                            if (epsilon>1.0) {
                                for (size_t k=0;k<graph.landmarks.size();++k) {
                                    double d_t_L=graph.dist_to_landmark[k][target];
                                    double d_v_L=graph.dist_to_landmark[k][v];
                                    double d_L_t=graph.dist_from_landmark[k][target];
                                    double d_L_v=graph.dist_from_landmark[k][v];
                                    
                                    if (d_v_L!=INF && d_t_L!=INF) h=std::max(h,d_v_L-d_t_L);
                                    if (d_L_v!=INF && d_L_t!=INF) h=std::max(h,d_L_t-d_L_v);
                                }
                            }
                            pq.push({tentative_g+h*epsilon,v});
                        }
                    }
                }
            }

            if (path_found) {
                result["distances"].push_back({
                    {"source",source},{"target",target},{"approx_shortest_distance",final_dist}
                });
            } else {
                if (best_upper_bound!=INF) {
                    result["distances"].push_back({
                        {"source",source},{"target",target},{"approx_shortest_distance",best_upper_bound}
                    });
                } else {
                    result["distances"].push_back({
                        {"source",source},{"target",target},{"approx_shortest_distance",-1.0}
                    });
                }
            }
            
            for(int node_idx:touched_nodes) g_score[node_idx]=INF;
        }
    }

    return result;
}
