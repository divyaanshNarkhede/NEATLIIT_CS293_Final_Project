#include "Graph.hpp"

KShortestpaths::KShortestpaths(const Graph& g): graph(g){
    numnodes=graph.numnodes;
    //now we can access the private members
}

json KShortestpaths::computepaths(const json& event){
    int id=event["id"];
    int source=event["source"];
    int target=event["target"];
    int k=event["k"];
    std::string mode=event["mode"];

    return computeinternal(source,target,k,id,mode);
}
bool KShortestpaths::findEdgeid(int id,int u,const Edge*& e){
    if(graph.Edgelook.count(id)){
        for(auto& pair:graph.Edgelook.at(id)){
            if(pair.first==u){
                e=&(graph.adjList.at(pair.first)[pair.second]);
                return true;
            }
        }
    }
    return false;
}
KShortestpaths::Path KShortestpaths::runDjikstra(
            int source,
            int final,
            const std::string mode,
            const std::set<int>& forbiddennodes,
            const std::set<int>& forbiddenedgeid
){
    std::vector<double> dist(numnodes,1e9);
    std::vector<int>parent(numnodes,-1);
    std::vector<int>parent_edgeid(numnodes,-1);
    dist[source]=0;
    using DI=std::pair<double,int>;
    std::priority_queue<DI,std::vector<DI>,std::greater<DI>> pq;
    pq.push({0.0,source});
    while(!pq.empty()){
        double d = pq.top().first;
        int u = pq.top().second;
        pq.pop();

        if(d>dist[u])continue;
        if(u!=source && forbiddennodes.count(u))continue;
        if(u==final) break;
        if(!graph.adjList.count(u))continue;
        for(const Edge& edge:graph.adjList.at(u)){
            if (!edge.isActive) continue;
            if (forbiddennodes.count(edge.final)) continue;
            if (forbiddenedgeid.count(edge.id)) continue;
            double edgecost=0.0;
            if(mode=="distance")edgecost=edge.length;
            else{
                edgecost=edge.averagetime;
            }
            if(dist[u]+edgecost<dist[edge.final]){
                dist[edge.final]=edgecost+dist[u];
                parent[edge.final]=u;
                parent_edgeid[edge.final]=edge.id;
                pq.push({dist[edge.final], edge.final});
            }
        }
    }
    Path result;
    if(dist[final] >= 1e9){
        result.cost=-1;
        return result;
    }
    result.cost=dist[final];
    int node=final;
    while(node!=source){
        result.nodes.push_back(node);
        result.edgeid.push_back(parent_edgeid[node]);
        node=parent[node];
    }
    result.nodes.push_back(source);
    std::reverse(result.nodes.begin(), result.nodes.end());
    std::reverse(result.edgeid.begin(), result.edgeid.end());

    return result;
            
}
json KShortestpaths::computeinternal(int source,int target,int k,int id,std::string mode){
    json output;
    output["id"]=id;
    output["paths"]=json::array();

    std::vector<Path> P;//final list of k shortest paths
    auto compare = [](const Path& a, const Path& b) { return a.cost > b.cost;};
    std::priority_queue<Path,std::vector<Path>,decltype(compare)>pq(compare);//potential paths
    std::set<std::vector<int>> B;//set to quickly check for duplicate paths in pq

    Path P1=runDjikstra(source,target,mode,{},{});
    if(P1.cost==-1){
        return output;
    }
    P.push_back(P1);
    for(int i=1;i<k;i++){
        Path& last=P.back();
        for(size_t j=0;j<last.nodes.size()-1;j++){
            int spur=last.nodes[j];
            std::set<int> forbidden_nodes;
            std::set<int> forbidden_edge_ids;
            double rootcost=0;
            std::vector<int> root_path_nodes;
            std::vector<int> root_path_edge_ids;

            for(size_t t=0;t<=j;t++){
                root_path_nodes.push_back(last.nodes[t]);
            }
            for(size_t t=0;t<j;t++){
                forbidden_nodes.insert(last.nodes[t]);
                
                int inital=last.nodes[t];
                int edge_id=last.edgeid[t];
                root_path_edge_ids.push_back(edge_id);

                const Edge* rootedge=nullptr;
                if(findEdgeid(edge_id,inital,rootedge)){
                    rootcost+=(mode=="distance")?rootedge->length:rootedge->averagetime;
                }
            }
            //forbid edgeds from all paths in P that share this root

            for(const Path& p:P){
                if(p.nodes.size()> j + 1){
                    bool shareroot=true;
                    for(size_t r=0;r<=j;r++){
                        if(p.nodes[r]!=last.nodes[r]){
                            shareroot=false;
                            break;
                        }
                    }
                    if(shareroot){
                        forbidden_edge_ids.insert(p.edgeid[j]);
                    }
                }
            }

            //find spur path(Djikstra start from 0)
            Path spurpath=runDjikstra(spur,target,mode,forbidden_nodes,forbidden_edge_ids);
            if(spurpath.cost!=-1){
                Path newpath;
                newpath.nodes=root_path_nodes;
                newpath.nodes.insert(newpath.nodes.end(),spurpath.nodes.begin()+1,spurpath.nodes.end());

                newpath.edgeid=root_path_edge_ids;
                newpath.edgeid.insert(newpath.edgeid.end(),spurpath.edgeid.begin(),spurpath.edgeid.end());

                newpath.cost=rootcost+spurpath.cost;

                if(B.find(newpath.nodes)==B.end()){
                    pq.push(newpath);
                    B.insert(newpath.nodes);
                }
            }
        }
        if(pq.empty()){
            break;
        }
        bool found=false;
        while(!pq.empty()){
            Path next =pq.top();
            pq.pop();
            B.erase(next.nodes);

            bool alreadyinP=false;
            for(const auto&p :P){
                if(p.nodes==next.nodes){
                    alreadyinP=true;
                    break;
                }
            }
            if(!alreadyinP){
                P.push_back(next);
                found=true;
                break;
            }
        }
        if(!found){
            break;
        }
    }
    for(const Path&p:P){
        json path_json;
        path_json["path"]=p.nodes;
        path_json["length"]=p.cost;
        output["paths"].push_back(path_json);
    }
    return output;
}