#pragma once
#include <vector>
#include <map>
#include <set>
#include <string>
#include <random>
#include <cmath>
#include "json.hpp" 

// --- Data Structures ---
struct Node {
    int id;
    double latitude;
    double longitude;
};

struct Edge {
    int from;
    int to;
    double weight;
};

struct Order {
    int id;               
    int original_index;   
    int pickup_node;
    int dropoff_node;
};

struct DriverRoute {
    int driver_id;
    std::vector<int> path_node_ids; 
    std::vector<int> order_ids;     
    double total_metric_score;
};

struct ALNSSolution {
    std::vector<std::vector<int>> routes;           
    std::vector<std::vector<int>> order_assignments; 
    double total_cost;
};

// --- Graph Class ---
class Graph {
private:
    std::vector<Edge> edges;
    std::map<int, std::vector<int>> adjacency_list;
    void build_edges_from_nodes();
    double calculate_distance_impl(int from, int to) const;

public:
    std::map<int, Node> nodes;
    
    Graph(); 
    Graph(const nlohmann::json& j);

    // Operations
    Node get_node(int id) const;
    std::vector<double> get_dijkstra_partial(int start_node, const std::set<int>& targets) const;
    std::vector<int> get_astar_path(int start, int end) const;
    
    void load_dummy_data();
    double calculate_distance(int from, int to) const;
};

// --- Scheduler Class ---
class DeliveryScheduler {
private:
    const Graph& graph;
    int depot_node;
    int num_drivers;
    std::vector<Order> all_orders;
    
    // Cache: [start_node][end_node] = time/cost
    std::map<int, std::map<int, double>> time_matrix;
    std::mt19937 rng;

    // Internal Helpers
    void build_time_matrix();
    double get_travel_time(int u, int v) const;
    
    // Logic Helpers
    std::vector<std::vector<int>> cluster_orders_kmeans(int k);
    DriverRoute solve_trp_greedy(int driver_id, const std::vector<int>& order_indices);
    
    // ALNS Helpers
    double evaluate_alns_solution(const ALNSSolution& sol) const;
    void alns_destroy(ALNSSolution& sol, std::vector<int>& removed, int count);
    void alns_repair(ALNSSolution& sol, const std::vector<int>& removed);

public:
    DeliveryScheduler(const Graph& g);
    
    nlohmann::json run_heuristic_strategy();
    nlohmann::json run_alns_strategy(double time_limit);
    nlohmann::json compute_schedule(const nlohmann::json& query);
};