#include<iostream>
#include<fstream>
#include<string>
#include<vector>
#include<unordered_map>
#include<set>
#include<unordered_set>
#include<queue>
#include<limits>
#include<algorithm>
#include<cmath>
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

class KShortestpaths;

class Graph{
    friend class KShortestpaths;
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
        json kshortestpaths_heuristic(const json& query);
        json approx_shortest_path(const json& query);
};

class KShortestpaths{
    private:
        const Graph& graph;
        int numnodes;

        struct Path{
            double cost;
            std::vector<int> nodes;
            std::vector<int> edgeid;
            Path():cost(0.0){}
            Path(double d,const std::vector<int>& n,const std::vector<int>& e):cost(d),nodes(n),edgeid(e){}
            //for priority queue
            bool operator>(const Path& b) {
                return cost>b.cost;
            }
            //for duplicate paths
            bool operator<(const Path& b){
                return nodes<b.nodes;
            }
        };
        Path runDjikstra(
            int source,
            int final,
            const std::string mode,
            const std::set<int>& forbiddennodes,
            const std::set<int>& forbiddenedge
        );
        bool findEdgeid(int id,int u,const Edge*& e);
        json computeinternal(int source,int target,int k,int id,std::string mode);

    public:
        KShortestpaths(const Graph& G);
        json computepaths(const json& event);
};