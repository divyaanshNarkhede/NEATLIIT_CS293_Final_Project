#ifndef GRAPH_HPP
#define GRAPH_HPP

#include <iostream>
#include <fstream>
#include <string>
#include <vector>
#include <unordered_map>
#include <set>
#include <unordered_set>
#include <queue>
#include <limits>
#include <algorithm>
#include <cmath>
#include <random>
#include <chrono>
#include <optional>
#include "json.hpp"

using json = nlohmann::json;

// ==========================================
// STRUCTS
// ==========================================

struct Node {
    int id;
    double latitude;
    double longitude;
    std::vector<std::string> pois;
};

struct Edge {
    int id;
    int initial;
    int final;
    double length;
    double averagetime;
    std::vector<double> speedprofile;
    bool oneway;
    std::string roadtype;
    bool isActive = true;
};

struct PathData {
    std::vector<int> nodes;
    std::vector<int> edge_id;
    double length{std::numeric_limits<double>::infinity()};
    
    bool operator==(const PathData& other) const {
        return nodes == other.nodes;
    }
    
    // For Min-Priority Queue (Smallest length at top)
    bool operator>(const PathData& other) const {
        return length > other.length;
    }
};

// ADDED: PathHash struct definition so it is visible to .cpp files
struct PathHash {
    size_t operator()(const std::vector<int>& v) const {
        size_t seed = 0;
        for (int i : v) {
            // Standard hash combination similar to boost::hash_combine
            seed ^= std::hash<int>{}(i) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
        }
        return seed;
    }
};

// Forward Declarations
class KShortestpaths;
class KShortestPathsHeuristic;
class ApproxShortestPath;

// ==========================================
// GRAPH CLASS
// ==========================================

class Graph {
    friend class KShortestpaths;
    friend class KShortestPathsHeuristic;
    friend class ApproxShortestPath;

private:
    int numnodes;
    std::vector<Node> nodes; 
    
    // Lookup Maps
    std::unordered_map<int, std::vector<std::pair<int, size_t>>> Edgelook;
    std::unordered_map<int, std::vector<std::pair<int, size_t>>> revEdgelook;
    std::unordered_map<int, std::vector<Edge>> adjList;
    std::unordered_map<int, std::vector<Edge>> revAdjList;

    // Phase 2 Part 3 Data
    std::vector<int> landmarks;
    std::vector<std::vector<double>> dist_from_landmark;
    std::vector<std::vector<double>> dist_to_landmark;

    void init_nodes(const json& graphdata);
    void init_edges(const json& graphdata);

    std::optional<Edge> get_edge(int u, int v) const;
    
    std::optional<Edge> getEdgeBetween(int u, int v) const {
        return get_edge(u, v);
    }

    std::vector<double> run_dijkstra_internal(int start_node, bool reverse) const;

public:
    Graph(const json& graphdata);
    
    // Public API
    json k_shortest_paths_heuristic(const json& query);
    json approx_shortest_path(const json& query);
    void precompute_landmarks();
};

// ==========================================
// PHASE 2 PART 1: K Shortest Paths (Exact)
// ==========================================
class KShortestpaths {
private:
    const Graph& graph;
    int numnodes;

    struct Path {
        double cost;
        std::vector<int> nodes;
        std::vector<int> edgeid;
        Path() : cost(0.0) {}
        Path(double d, const std::vector<int>& n, const std::vector<int>& e) 
            : cost(d), nodes(n), edgeid(e) {}
        
        bool operator>(const Path& b) const { return cost > b.cost; }
        bool operator<(const Path& b) const { return nodes < b.nodes; }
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


// ==========================================
// PHASE 2 PART 2: K Shortest Paths (Heuristic)
// ==========================================
class KShortestPathsHeuristic {
private:
    const Graph& graph;

    PathData dijkstra(int source, int target, 
                     const std::unordered_map<int, double>& penalty_map, 
                     const std::set<int>& forbidden_nodes) const;
    
    std::vector<PathData> iterative_penalty_method(int source, int target, int k);
    
    double calculate_edge_overlap(const std::vector<int>& edges1, const std::vector<int>& edges2) const;
    
    std::vector<PathData> select_paths_with_heuristic(
        const std::vector<PathData>& candidate_paths,
        int k, double overlap_threshold,
        double shortest_length) const;

public:
    explicit KShortestPathsHeuristic(const Graph& g) : graph(g) {}
    json k_shortest_paths_heuristic(const json& query);
};


// ==========================================
// PHASE 2 PART 3: Approx Shortest Path
// ==========================================
class ApproxShortestPath {
    private:
        Graph& graph;
        
        std::vector<int> visited;       
        int visited_token;              
        std::vector<double> g_score;    
        std::vector<int> touched_nodes; 

    public:
        ApproxShortestPath(Graph& G);
        json compute(const json& query);
};

inline std::vector<double> Graph::run_dijkstra_internal(int start_node, bool reverse) const {
    std::vector<double> dist(numnodes, std::numeric_limits<double>::infinity());
    using PDI = std::pair<double, int>;
    std::priority_queue<PDI, std::vector<PDI>, std::greater<PDI>> pq;

    if (start_node >= 0 && start_node < numnodes) {
        dist[start_node] = 0.0;
        pq.push({0.0, start_node});
    }

    const auto& adj = reverse ? revAdjList : adjList;

    while (!pq.empty()) {
        double d = pq.top().first;
        int u = pq.top().second;
        pq.pop();

        if (d > dist[u]) continue;
        
        if (adj.find(u) != adj.end()) {
            for (const auto& edge : adj.at(u)) {
                if (!edge.isActive) continue;
                if (dist[u] + edge.length < dist[edge.final]) {
                    dist[edge.final] = dist[u] + edge.length;
                    pq.push({dist[edge.final], edge.final});
                }
            }
        }
    }
    return dist;
}

inline void Graph::precompute_landmarks() {
    // FIXED: Use size_t to avoid signed/unsigned comparison warnings
    size_t k_target = (numnodes > 5000) ? 6 : 3; 
    
    std::vector<std::pair<int, int>> node_degrees;
    node_degrees.reserve(numnodes);
    for(int i = 0; i < numnodes; ++i) {
        int deg = 0;
        if(adjList.count(i)) deg += adjList.at(i).size();
        if(revAdjList.count(i)) deg += revAdjList.at(i).size();
        node_degrees.push_back({deg, i});
    }
    
    std::sort(node_degrees.begin(), node_degrees.end(), [](const auto& a, const auto& b) {
        return a.first > b.first;
    });

    landmarks.clear();
    dist_from_landmark.clear();
    dist_to_landmark.clear();

    for (const auto& p : node_degrees) {
        if (landmarks.size() >= k_target) break;
        int candidate = p.second;
        
        bool too_close = false;
        for (int existing : landmarks) {
            double lat1 = nodes[candidate].latitude;
            double lon1 = nodes[candidate].longitude;
            double lat2 = nodes[existing].latitude;
            double lon2 = nodes[existing].longitude;
            
            double dist = std::sqrt(std::pow(lat1 - lat2, 2) + std::pow(lon1 - lon2, 2));
            if (dist < 0.02) { 
                too_close = true; 
                break; 
            }
        }
        if (!too_close || landmarks.empty()) {
            landmarks.push_back(candidate);
        }
    }
    
    size_t idx = 0;
    while (landmarks.size() < k_target && idx < node_degrees.size()) {
        int cand = node_degrees[idx].second;
        bool exists = false;
        for(int l : landmarks) if(l == cand) exists = true;
        if(!exists) landmarks.push_back(cand);
        idx++;
    }

    for (int lm_id : landmarks) {
        dist_from_landmark.push_back(run_dijkstra_internal(lm_id, false)); 
        dist_to_landmark.push_back(run_dijkstra_internal(lm_id, true));   
    }
}

inline void Graph::init_nodes(const json& graphdata) {
    this->numnodes = graphdata["meta"]["nodes"];
    if (numnodes <= 0) throw std::invalid_argument("Invalid nodes");

    this->nodes.resize(this->numnodes);
    for (auto& jsonnode : graphdata["nodes"]) {
        Node N;
        N.id = jsonnode["id"];
        if (N.id < 0 || N.id >= numnodes) continue; 
        N.latitude = jsonnode["lat"];
        N.longitude = jsonnode["lon"];
        if (jsonnode.contains("pois")) {
            for (auto& poi : jsonnode["pois"]) N.pois.push_back(poi);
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
            for (auto& speed : jsonedge["speed_profile"]) E.speedprofile.push_back(speed);
        }

        this->adjList[E.initial].push_back(E);
        this->Edgelook[E.id].push_back({E.initial, this->adjList[E.initial].size() - 1});

        Edge revE = E;
        revE.initial = E.final;
        revE.final = E.initial;
        this->revAdjList[revE.initial].push_back(revE);

        if (!E.oneway) {
            Edge back = E;
            back.initial = E.final;
            back.final = E.initial;
            this->adjList[back.initial].push_back(back);
            this->Edgelook[E.id].push_back({back.initial, this->adjList[back.initial].size() - 1});

            Edge backRev = back;
            backRev.initial = back.final;
            backRev.final = back.initial;
            this->revAdjList[backRev.initial].push_back(backRev);
        }
    }
}

inline Graph::Graph(const json& graphdata) {
    init_nodes(graphdata);
    init_edges(graphdata);
    precompute_landmarks();
}

inline std::optional<Edge> Graph::get_edge(int u, int v) const {
    auto it = adjList.find(u);
    if (it == adjList.end()) return std::nullopt;
    for (const Edge& edge : it->second) {
        if (edge.final == v && edge.isActive) return edge;
    }
    return std::nullopt;
}

#endif // GRAPH_HPP