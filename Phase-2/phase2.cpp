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
        if(!E.oneway){
            Edge backward =E;
            backward.initial=E.final;
            backward.final=E.initial;

            this->adjList[backward.initial].push_back(backward);
            this->Edgelook[E.id].push_back({backward.initial,this->adjList[backward.initial].size()-1})  ;
        }
    }
}

json Graph::kshortestpaths_heuristic(const json& query){
    int source=query["source"];
    int destination=query["target"];
    int k=query["k"];

    double overlap_threshold = query["overlap_threshold"];
    (void)overlap_threshold;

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


