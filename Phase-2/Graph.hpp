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
#include<random>
#include<chrono>
#include<optional>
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

struct PathData{
    std::vector<int> nodes;
    std::vector<int> edge_id;
    double length{std::numeric_limits<double>::infinity()};
};

class KShortestpaths;

class Graph{
    friend class KShortestpaths;
    private:
        int numnodes;
        std::vector<Node> nodes; // where index is the id of the node
        std::unordered_map<int,std::vector<std::pair<int,size_t>>>Edgelook;
        std::unordered_map<int,std::vector<std::pair<int,size_t>>> revEdgelook;
        //key of the map is the id of the edge and the value is {startnode,index of the edge in adj[startnode]}
        std::unordered_map<int,std::vector<Edge>>adjList;
        std::unordered_map<int,std::vector<Edge>> revAdjList;
        std::vector<int> landmarks;
        std::vector<std::vector<double>> dist_from_landmark;
        std::vector<std::vector<double>> dist_to_landmark;
        
        std::optional<Edge> get_edge(int u, int v) const;

        double calculate_path_length(const std::vector<int>& path_nodes) const;
        std::vector<int> calculate_path_edges(const std::vector<int>& path_nodes) const;
        PathData dijkstra(int source, int target, const std::set<std::pair<int, int>>& forbidden_edges) const;
        
        bool path_list_contains(const std::vector<PathData>& container, const PathData& path) const;
        std::vector<PathData> yens_algorithm(int source, int target, int k);
        double calculate_edge_overlap(const std::vector<int>& edges1, const std::vector<int>& edges2) const;
        double calculate_total_penalty(const std::vector<PathData>& current_selection,const PathData& candidate, double overlap_threshold,double shortest_length) const;
        std::vector<PathData> select_paths_with_heuristic(const std::vector<PathData>& candidate_paths,int k, double overlap_threshold,double shortest_length) const;
        //key is the id of the source node and the value is the vector of the outgoing edges from the starting node
        std::vector<double> run_landmark_dijkstra(int start_node, bool reverse = false) const;
        void select_landmarks(int k = 20);
        double alt_heuristic(int u, int t) const;
        double euclidean_dist(int node_id_a, int node_id_b) const;

    public:
        Graph(const json& graphdata);
        json k_shortest_paths_heuristic(const json& query);
        json approx_shortest_path(const json& query);
        void preprocess();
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