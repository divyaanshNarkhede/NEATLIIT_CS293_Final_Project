#include<string>
#include<vector>
#include<unordered_map>
#include "json.hpp"
using json=nlohmann::json;

struct Node{
    int id;
    double latitude;
    double longitude;
    std::vector<std::string> pois;
};

struct Edge{
    int id;
    int initial;
    int final;
    double length;
    double averagetime;
    std::vector<double> speedprofile;
    bool oneway;
    std::string roadtype;
    bool isActive=true;
};

bool containsforbidden(const std::vector<int>& forbiddenindex,int index);
bool containsforbiddenroad(const std::vector<std::string>& forbiddenroad,const std::string& road);

class Graph{
    private:
        int numnodes;
        std::vector<Node> nodes; // where index is the id of the node
        std::unordered_map<int,std::vector<std::pair<int,size_t>>>Edgelook;
        //key of the map is the id of the edge and the value is {startnode,index of the edge in adj[startnode]}
        std::unordered_map<int,std::vector<Edge>>adjList;
        //key is the id of the source node and the value is the vector of the outgoing edges from the starting node
        double traveltime(const Edge& edge,double starttime);
    public:
        Graph(const json& graphdata);
        json handleupdate(const json& event);
        json shortestpath(const json& query);
        json knn(const json& query);
        json kshortestpaths_heuristic(const json& query);
        int nearestnode(double lat,double lon);
        double euclidean(double lata,double lona,double latb,double lonb);
};