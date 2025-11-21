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
class ApproxShortestPath;

class Graph{
    friend class KShortestpaths;
    friend class ApproxShortestPath;

    private:
        int numnodes;
        std::vector<Node> nodes; // where index is the id of the node
        std::unordered_map<int,std::vector<std::pair<int,size_t>>>Edgelook;
        std::unordered_map<int,std::vector<std::pair<int,size_t>>> revEdgelook;
        //key of the map is the id of the edge and the value is {startnode,index of the edge in adj[startnode]}
        std::unordered_map<int,std::vector<Edge>>adjList;
        std::unordered_map<int,std::vector<Edge>> revAdjList;

        void init_nodes(const json& graphdata);
        void init_edges(const json& graphdata);
        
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

        std::vector<int> landmarks;
        std::vector<std::vector<double>> dist_from_landmark;
        std::vector<std::vector<double>> dist_to_landmark;
    
    public:
        Graph(const json& graphdata);
        json k_shortest_paths_heuristic(const json& query);

        json approx_shortest_path(const json& query);
        void precompute_landmarks();
       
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

class ApproxShortestPath {
    private:
        Graph& graph;

        std::vector<double> compute_dijkstra_one_to_all(int start_node, bool reverse_graph);

        void initialize_landmarks(int k);

    public:
        ApproxShortestPath(Graph& G);
        json compute(const json& query);
};

inline void Graph::init_nodes(const json& graphdata) {
    this->numnodes = graphdata["meta"]["nodes"];

    if (numnodes <= 0) {
        throw std::invalid_argument("Invalid number of nodes in graph data");
    }

    this->nodes.resize(this->numnodes);

    for (auto& jsonnode : graphdata["nodes"]) {
        Node N;
        N.id = jsonnode["id"];

        if (N.id < 0 || N.id >= numnodes) {
            throw std::out_of_range("Node ID out of range: " + std::to_string(N.id));
        }

        N.latitude = jsonnode["lat"];
        N.longitude = jsonnode["lon"];

        if (jsonnode.contains("pois")) {
            for (auto& poi : jsonnode["pois"]) {
                N.pois.push_back(poi);
            }
        }
        this->nodes[N.id] = N;
    }
}

inline void Graph::init_edges(const json& graphdata) {
    for (auto& jsonedge : graphdata["edges"]) {
        Edge E;
        E.id = jsonedge["id"];
        E.initial = jsonedge["u"];
        E.final = jsonedge["v"];
        E.length = jsonedge["length"];
        E.averagetime = jsonedge["average_time"];
        E.oneway = jsonedge["oneway"];
        E.roadtype = jsonedge["road_type"];
        E.isActive = true;

        if (jsonedge.contains("speed_profile")) {
            E.speedprofile.clear();
            for (auto& speed : jsonedge["speed_profile"]) {
                E.speedprofile.push_back(speed);
            }
        }

        this->adjList[E.initial].push_back(E);
        this->Edgelook[E.id].push_back({E.initial, this->adjList[E.initial].size() - 1});

        // Reverse edge for reverse graph
        Edge fwd_rev = E;
        fwd_rev.initial = E.final;
        fwd_rev.final = E.initial;
        this->revAdjList[fwd_rev.initial].push_back(fwd_rev);

        // Add backward edge if road is two-way
        if (!E.oneway) {
            Edge backward = E;
            backward.initial = E.final;
            backward.final = E.initial;

            this->adjList[backward.initial].push_back(backward);
            this->Edgelook[E.id].push_back({backward.initial, this->adjList[backward.initial].size() - 1});

            Edge back_rev = backward;
            back_rev.initial = backward.final;
            back_rev.final = backward.initial;
            this->revAdjList[back_rev.initial].push_back(back_rev);
        }
    }
}

inline Graph::Graph(const json& graphdata) {
    init_nodes(graphdata);
    init_edges(graphdata);

    precompute_landmarks();
}

inline void Graph::precompute_landmarks() {}

