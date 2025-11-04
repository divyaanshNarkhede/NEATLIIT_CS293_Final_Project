#include<iostream>
#include<algorithm>
#include<cmath>
#include<limits>
#include<queue>
#include<unordered_set>
#include "Graph.hpp"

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

json Graph::handleupdate(const json& event){
    std::string type=event["type"];
    int id=event["edge_id"];
    if(Edgelook.count(id)==0){
        return{{"done",false}};
    }
    if(type=="remove_edge"){
        for(auto& e:Edgelook[id]){
            int start=e.first;
            int endindex=e.second;
            adjList[start][endindex].isActive=false;
        }
        return{{"done",true}};
    }
    if(type=="modify_edge"){
        bool applied=false;
        for(auto& e:Edgelook[id]){
            int start=e.first;
            int endindex=e.second;
            Edge& ref=adjList[start][endindex];
            if(event.contains("patch")){
                const json& patch=event["patch"];
                if(patch.contains("length")){
                    ref.length=patch["length"];
                }
                if(patch.contains("average_time")){
                    ref.averagetime=patch["average_time"];
                }
                if(patch.contains("speed_profile")){
                    ref.speedprofile.clear();
                    for(auto& speed:patch["speed_profile"]){
                        ref.speedprofile.push_back(speed);
                    }
                }
                if(patch.contains("road_type")){
                    ref.roadtype=patch["road_type"];
                }
            }
            ref.isActive=true;
            applied=true;
        }
        return{{"done",applied}};
    }
    return{{"done",false}};
}

double Graph::traveltime(const Edge& edge, double start_time_s) {
    if(edge.speedprofile.empty()) {
        return edge.averagetime;
    }

    double curr_time=start_time_s;
    double dist_left=edge.length;
    double total_time=0.0;
    int slots = edge.speedprofile.size();
    while(dist_left > 1e-6) {
        double day_time = fmod(curr_time, 86400.0);
        if(day_time < 0) day_time += 86400.0;
        int idx = static_cast<int>(day_time / 900.0);
        if(idx >= slots) idx = 0;

        double speed = edge.speedprofile[idx];
        double slot_end = (idx + 1) * 900.0;
        if(slot_end > 86400.0) slot_end = 86400.0;
        double time_in_slot = slot_end - day_time;
        if(time_in_slot <= 0) time_in_slot = 900.0;

        if(speed < 1e-6) {
            curr_time += time_in_slot;
            total_time += time_in_slot;
            continue;
        }

        double dist_coverable = speed * time_in_slot;
        if(dist_coverable >= dist_left - 1e-6) {
            total_time += dist_left / speed;
            break;
        }
        dist_left -= dist_coverable;
        total_time += time_in_slot;
        curr_time += time_in_slot;
    }
    return total_time;
}
bool containsforbidden(const std::vector<int>& forbiddenindex,int index){
    for(auto h:forbiddenindex){
        if(h==index){
            return true;
        }
    }
    return false;
}
bool containsforbiddenroad(const std::vector<std::string>& forbiddenroad,const std::string& road){
    for(auto h:forbiddenroad){
        if(h==road){
            return true;
        }
    }
    return false;
}
json Graph::shortestpath(const json& query){
    int source=query["source"];
    int destination=query["target"];
    std::string mode=query["mode"];
    std::vector<int> forbiddenindex;
    std::vector<std::string> forbiddenroads;
    if(query.contains("constraints")){
        const json& constraints=query["constraints"];
        if(constraints.contains("forbidden_nodes")){
            for(auto h:constraints["forbidden_nodes"]){
                forbiddenindex.push_back(h);
            }
        }
        if(constraints.contains("forbidden_road_types")){
            for(auto h:constraints["forbidden_road_types"]){
                forbiddenroads.push_back(h);
            }
        }
    }
    if(source==destination){
        json output;
        output["id"]=query["id"];
        output["possible"]=true;
        output["path"].push_back(source);
        if(mode=="time"){
            output["minimum_time"]=0.0;
        }
        else if(mode=="distance"){
            output["minimum_distance"]=0.0;
        }
        return output;
    }
    using DI=std::pair<double,int>;
    std::priority_queue<DI,std::vector<DI>,std::greater<DI>> pq;
    std::vector<double> dist (numnodes,1e9);
    std::vector<double>Time(numnodes,1e9);
    std::vector<int> parent(numnodes,-1);
    std::vector<int> path;
    if(mode=="distance"){
        dist[source]=0;
        pq.push({0.0,source});
        while(!pq.empty()){
            auto p=pq.top();
            pq.pop();
            int node=p.second;
            if(node==destination){
                break;
            }
            if(p.first>dist[node]){
                continue;
            }
            for(auto e:adjList[node]){
                if(!containsforbidden(forbiddenindex,e.final) && e.isActive && !containsforbiddenroad(forbiddenroads,e.roadtype)){
                    if(dist[node]+e.length<dist[e.final]){
                        dist[e.final]=dist[node]+e.length;
                        pq.push({dist[e.final],e.final});
                        parent[e.final]=node;
                    }
                }
            }
        }
    }
    if(mode=="time"){
        Time[source]=0;
        pq.push({0.0,source});
         while(!pq.empty()){
            auto p=pq.top();
            pq.pop();
            int node=p.second;
            if(node==destination){
                break;
            }
            if(p.first>Time[node]){
                continue;
            }
            for(auto e:adjList[node]){
                if(!containsforbidden(forbiddenindex,e.final) && e.isActive && !containsforbiddenroad(forbiddenroads,e.roadtype)){
                    double travelt=traveltime(e,Time[node]);
                    if(Time[node]+travelt<Time[e.final]){
                        Time[e.final]=Time[node]+travelt;
                        pq.push({Time[e.final],e.final});
                        parent[e.final]=node;
                    }
                }
            }
        }
    }
    

    if(parent[destination]!=-1){
        int node=destination;
        while(parent[node]!=-1){
            path.push_back(node);
            node=parent[node];
        }
        path.push_back(node);
        reverse(path.begin(),path.end());

        json output;
        output["id"]=query["id"];
        output["possible"]=true;
        if(mode=="time"){
            output["minimum_time"]=Time[destination];
        }
        else if(mode=="distance"){
            output["minimum_distance"]=dist[destination];
        }
        for(auto e:path){
            output["path"].push_back(e);
        }
        return output;
    }
    else{
        json output;
        output["id"]=query["id"];
        output["possible"]=false;
        return output;
    }
}

double Graph::euclidean(double lata,double lona,double latb,double lonb) {
    return sqrt((lata-latb)*(lata-latb)+(lona-lonb)*(lona-lonb));
}
int Graph::nearestnode(double lat,double lon){
    std::pair<double,int> dist={1e9,-1};
    for(auto n:nodes){
        if(dist.first>euclidean(lat,lon,n.latitude,n.longitude)){
            dist={euclidean(lat,lon,n.latitude,n.longitude),n.id};
        }
    }
    return dist.second;
}
json Graph::knn(const json& query) {
    std::string poi=query["poi"];
    double lat=query["query_point"]["lat"];
    double lon=query["query_point"]["lon"];
    int k=query["k"];
    size_t limit=k>0?static_cast<size_t>(k):0;
    std::string metric=query["metric"];
     
    std::priority_queue<std::pair<double,int>,std::vector<std::pair<double,int>>,std::less<std::pair<double,int>>>pq;

    if(metric=="euclidean") {
        for(int i=0;i<numnodes;i++) {
            if(std::find(nodes[i].pois.begin(),nodes[i].pois.end(),poi)!=nodes[i].pois.end()) {
               pq.push({euclidean(lat,lon,nodes[i].latitude,nodes[i].longitude),i});
            }
        }
        while(pq.size()>limit) {
            pq.pop();
        }
        json output;
        output["nodes"]=json::array();
        while(!pq.empty()) {
            output["nodes"].push_back(pq.top().second);
            pq.pop();
        }
        std::reverse(output["nodes"].begin(),output["nodes"].end());
        output["id"]=query["id"];
        return output;
    }
    if(metric=="shortest_path"){
        int start=nearestnode(lat,lon);
        if(start==-1){
            json output;
            output["nodes"]=json::array();
            output["id"]=query["id"];
            return output;
        }
        std::vector<double> dist(numnodes,1e9);
        using DI=std::pair<double,int>;
        std::priority_queue<DI,std::vector<DI>,std::greater<DI>> pq;
        dist[start]=0.0;
        pq.push({0.0,start});
        while(!pq.empty()){
            auto e=pq.top();
            pq.pop();
            int node=e.second;
            double dis=e.first;
            if(dis>dist[node])continue;
            for(auto adj:adjList[node]){
                if(dist[node]+adj.length<dist[adj.final]){
                    dist[adj.final]=dist[node]+adj.length;
                    pq.push({dist[adj.final],adj.final});
                }
            }
        }
        std::priority_queue<DI,std::vector<DI>,std::less<DI>> finalpq;
        for(auto h:nodes){
            if(std::find(h.pois.begin(),h.pois.end(),poi)!=h.pois.end() && dist[h.id]<1e9){
                finalpq.push({dist[h.id],h.id});
                if(finalpq.size()>limit){
                    finalpq.pop();
                }
            }
        }
        json output;
        output["nodes"]=json::array();
        while(!finalpq.empty()){
            output["nodes"].push_back(finalpq.top().second);
            finalpq.pop();
        }
        std::reverse(output["nodes"].begin(),output["nodes"].end());
        output["id"]=query["id"];
        return output;
    }  
    json output;
    output["nodes"]=json::array();
    output["id"]=query["id"];
    return output;
} 
