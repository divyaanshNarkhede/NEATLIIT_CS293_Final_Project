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

json Graph::knn(const json& event){
    json result;
    if(!event.contains("k")||!event.contains("poi")){
        if(event.contains("id")){
            result["id"]=event["id"];
        }
        result["nodes"]=json::array();
        return result;
    }

    if(event.contains("id")){
        result["id"]=event["id"];
    }

    int k=event["k"].get<int>();
    if(k<=0){
        result["nodes"]=json::array();
        return result;
    }

    std::string poi=event["poi"].get<std::string>();
    std::string metric="euclidean";
    if(event.contains("metric")){
        metric=event["metric"].get<std::string>();
    }

    double qlat=0.0;
    double qlon=0.0;
    bool haspoint=false;
    if(event.contains("location")){
        const json& loc=event["location"];
        if(loc.contains("lat")){
            qlat=loc["lat"].get<double>();
        }
        if(loc.contains("lon")){
            qlon=loc["lon"].get<double>();
        }
        haspoint=true;
    }
    if(!haspoint&&event.contains("point")){
        const json& loc=event["point"];
        if(loc.contains("lat")){
            qlat=loc["lat"].get<double>();
        }
        if(loc.contains("lon")){
            qlon=loc["lon"].get<double>();
        }
        haspoint=true;
    }
    if(!haspoint&&event.contains("query_point")){
        const json& loc=event["query_point"];
        if(loc.contains("lat")){
            qlat=loc["lat"].get<double>();
        }
        if(loc.contains("lon")){
            qlon=loc["lon"].get<double>();
        }
        haspoint=true;
    }

    if(!haspoint&&this->numnodes>0){
        qlat=this->nodes[0].latitude;
        qlon=this->nodes[0].longitude;
    }

    std::vector<std::pair<double,int>> scored;
    scored.reserve(this->numnodes);

    auto matchespoi=[&](const Node& node){
        if(poi=="*"){
            return true;
        }
        return std::find(node.pois.begin(),node.pois.end(),poi)!=node.pois.end();
    };

    if(metric=="shortest_path"){
        int startnode=-1;
        if(event.contains("start_node")){
            startnode=event["start_node"].get<int>();
        }
        if(startnode<0||startnode>=this->numnodes){
            startnode=this->nearestnode(qlat,qlon);
        }
        if(startnode<0||startnode>=this->numnodes){
            result["nodes"]=json::array();
            return result;
        }

        std::priority_queue<std::pair<double,int>,std::vector<std::pair<double,int>>,std::greater<std::pair<double,int>>> pq;
        std::vector<double> dist(this->numnodes,std::numeric_limits<double>::infinity());
        dist[startnode]=0.0;
        pq.push({0.0,startnode});

        while(!pq.empty()){
            auto [currCost,currNode]=pq.top();
            pq.pop();
            if(currCost>dist[currNode]){
                continue;
            }

            auto it=this->adjList.find(currNode);
            if(it==this->adjList.end()){
                continue;
            }
            for(const auto& edge:it->second){
                if(!edge.isActive){
                    continue;
                }
                int next=edge.final;
                if(next<0||next>=this->numnodes){
                    continue;
                }
                double weight=edge.length;
                if(!std::isfinite(weight)){
                    continue;
                }
                double newcost=currCost+weight;
                if(newcost+1e-9<dist[next]){
                    dist[next]=newcost;
                    pq.push({newcost,next});
                }
            }
        }

        for(const auto& node:this->nodes){
            if(!matchespoi(node)){
                continue;
            }
            if(node.id<0||node.id>=this->numnodes){
                continue;
            }
            double d=dist[node.id];
            if(!std::isfinite(d)){
                continue;
            }
            scored.push_back({d,node.id});
        }
    }else{
        for(const auto& node:this->nodes){
            if(!matchespoi(node)){
                continue;
            }
            double dx=qlat-node.latitude;
            double dy=qlon-node.longitude;
            double d=std::sqrt(dx*dx+dy*dy);
            scored.push_back({d,node.id});
        }
    }

    std::sort(scored.begin(),scored.end(),[](const std::pair<double,int>& a,const std::pair<double,int>& b){
        if(std::abs(a.first-b.first)<1e-9){
            return a.second<b.second;
        }
        return a.first<b.first;
    });

    json nodesjson=json::array();
    for(size_t i=0;i<scored.size()&&i<(size_t)k;i++){
        nodesjson.push_back(scored[i].second);
    }
    result["nodes"]=nodesjson;
    return result;
}

double Graph::euclidean(double lata,double lona,double latb,double lonb){
    double dx=lata-latb;
    double dy=lona-lonb;
    return std::sqrt(dx*dx+dy*dy);
}

int Graph::nearestnode(double lat,double lon){
    double best=std::numeric_limits<double>::infinity();
    int bestid=-1;
    for(const auto& node:this->nodes){
        double d=this->euclidean(lat,lon,node.latitude,node.longitude);
        if(d<best){
            best=d;
            bestid=node.id;
        }
    }
    return bestid;
}