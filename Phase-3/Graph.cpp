#include "Graph.hpp"
#include <iostream>
#include <cmath>
#include <limits>
#include <set>
#include <algorithm>
#include <chrono>
#include <queue>
#include <numeric>
#include <unordered_map>
#include <random>
#include <map>

// ==========================================
//            GRAPH IMPLEMENTATION
// ==========================================

// Earth radius in meters
const double EARTH_RADIUS = 6371000.0;

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

double haversine_distance(const Node& a, const Node& b) {
    double lat1 = a.latitude * M_PI / 180.0;
    double lon1 = a.longitude * M_PI / 180.0;
    double lat2 = b.latitude * M_PI / 180.0;
    double lon2 = b.longitude * M_PI / 180.0;
    
    double dlat = lat2 - lat1;
    double dlon = lon2 - lon1;
    
    double a_val = sin(dlat/2) * sin(dlat/2) + 
                   cos(lat1) * cos(lat2) * sin(dlon/2) * sin(dlon/2);
    double c = 2.0 * atan2(sqrt(a_val), sqrt(1.0 - a_val));
    
    return EARTH_RADIUS * c;
}

double euclidean_distance(const Node& a, const Node& b) {
    return std::sqrt(std::pow(a.latitude - b.latitude, 2) + 
                     std::pow(a.longitude - b.longitude, 2));
}

double dist_sq(const Node& a, const Node& b) {
    return std::pow(a.latitude - b.latitude, 2) + std::pow(a.longitude - b.longitude, 2);
}

void Graph::build_edges_from_nodes() {
    edges.clear();
    adjacency_list.clear();
    
    // Create edges between nearby nodes
    for (const auto& node1 : nodes) {
        for (const auto& node2 : nodes) {
            if (node1.first != node2.first) {
                double distance = euclidean_distance(node1.second, node2.second);
                if (distance < 1.5) {
                    edges.push_back({node1.first, node2.first, distance});
                    adjacency_list[node1.first].push_back(edges.size() - 1);
                }
            }
        }
    }
}

double Graph::calculate_distance_impl(int from, int to) const {
    if (from == to) return 0.0;
    
    auto from_it = nodes.find(from);
    auto to_it = nodes.find(to);
    
    if (from_it == nodes.end() || to_it == nodes.end()) {
        return std::numeric_limits<double>::max();
    }
    
    // Check if we have a direct edge
    auto adj_it = adjacency_list.find(from);
    if (adj_it != adjacency_list.end()) {
        for (int edge_idx : adj_it->second) {
            if (edges[edge_idx].to == to) {
                return edges[edge_idx].weight;
            }
        }
    }
    
    // Fallback to Euclidean distance
    return euclidean_distance(from_it->second, to_it->second);
}

double Graph::calculate_distance(int from, int to) const {
    return calculate_distance_impl(from, to);
}

Graph::Graph() {
    load_dummy_data();
}

Graph::Graph(const nlohmann::json& j) {
    if (j.contains("nodes") && j["nodes"].is_array() && !j["nodes"].empty()) {
        for (const auto& n : j["nodes"]) {
            int id = n.value("id", -1);
            if (id != -1) {
                nodes[id] = {
                    id, 
                    n.value("latitude", 0.0), 
                    n.value("longitude", 0.0)
                };
            }
        }
        build_edges_from_nodes();
    } else {
        load_dummy_data();
    }
}

void Graph::load_dummy_data() {
    int grid_size = 10;
    for(int i = 0; i < grid_size; ++i) {
        for(int j = 0; j < grid_size; ++j) {
            int id = i * grid_size + j;
            nodes[id] = {id, (double)i, (double)j};
        }
    }
    build_edges_from_nodes();
}

Node Graph::get_node(int id) const {
    auto it = nodes.find(id);
    if(it != nodes.end()) return it->second;
    return {id, 0.0, 0.0};
}

std::vector<double> Graph::get_dijkstra_partial(int start_node, const std::set<int>& targets) const {
    if (nodes.empty() || nodes.find(start_node) == nodes.end()) {
        return {};
    }

    int max_node_id = 0;
    for (const auto& node : nodes) {
        if (node.first > max_node_id) max_node_id = node.first;
    }
    
    std::vector<double> dist(max_node_id + 1, std::numeric_limits<double>::max());
    dist[start_node] = 0.0;
    
    using QueueElement = std::pair<double, int>;
    std::priority_queue<QueueElement, std::vector<QueueElement>, std::greater<QueueElement>> pq;
    pq.push({0.0, start_node});
    
    std::set<int> remaining_targets = targets;
    
    while (!pq.empty() && !remaining_targets.empty()) {
        double current_dist = pq.top().first;
        int current_node = pq.top().second;
        pq.pop();
        
        if (current_dist > dist[current_node]) continue;
        
        if (remaining_targets.count(current_node)) {
            remaining_targets.erase(current_node);
        }
        
        auto adj_it = adjacency_list.find(current_node);
        if (adj_it != adjacency_list.end()) {
            for (int edge_idx : adj_it->second) {
                const Edge& edge = edges[edge_idx];
                if (edge.from != current_node) continue;
                
                int neighbor = edge.to;
                double new_dist = dist[current_node] + edge.weight;
                
                if (new_dist < dist[neighbor]) {
                    dist[neighbor] = new_dist;
                    pq.push({new_dist, neighbor});
                }
            }
        }
    }
    return dist;
}

std::vector<int> Graph::get_astar_path(int start, int end) const {
    if (start == end) return {start};
    if (nodes.find(start) == nodes.end() || nodes.find(end) == nodes.end()) return {start, end};
    
    int max_node_id = 0;
    for (const auto& node : nodes) {
        if (node.first > max_node_id) max_node_id = node.first;
    }
    
    std::vector<double> g_score(max_node_id + 1, std::numeric_limits<double>::max());
    std::vector<double> f_score(max_node_id + 1, std::numeric_limits<double>::max());
    std::vector<int> came_from(max_node_id + 1, -1);
    
    g_score[start] = 0.0;
    f_score[start] = euclidean_distance(nodes.at(start), nodes.at(end));
    
    auto cmp = [&](int left, int right) { return f_score[left] > f_score[right]; };
    std::priority_queue<int, std::vector<int>, decltype(cmp)> open_set(cmp);
    open_set.push(start);
    
    while (!open_set.empty()) {
        int current = open_set.top();
        open_set.pop();
        
        if (current == end) {
            std::vector<int> path;
            int node = end;
            while (node != -1) {
                path.push_back(node);
                node = came_from[node];
            }
            std::reverse(path.begin(), path.end());
            return path;
        }
        
        auto adj_it = adjacency_list.find(current);
        if (adj_it != adjacency_list.end()) {
            for (int edge_idx : adj_it->second) {
                const Edge& edge = edges[edge_idx];
                if (edge.from != current) continue;
                
                int neighbor = edge.to;
                double tentative_g_score = g_score[current] + edge.weight;
                
                if (tentative_g_score < g_score[neighbor]) {
                    came_from[neighbor] = current;
                    g_score[neighbor] = tentative_g_score;
                    f_score[neighbor] = g_score[neighbor] + euclidean_distance(nodes.at(neighbor), nodes.at(end));
                    open_set.push(neighbor);
                }
            }
        }
    }
    return {start, end};
}

// ==========================================
//      DELIVERY SCHEDULER IMPLEMENTATION
// ==========================================

DeliveryScheduler::DeliveryScheduler(const Graph& g) : graph(g) {
    std::random_device rd;
    rng = std::mt19937(rd());
}

void DeliveryScheduler::build_time_matrix() {
    time_matrix.clear();
    std::set<int> pois;
    pois.insert(depot_node);
    for(const auto& o : all_orders) {
        pois.insert(o.pickup_node);
        pois.insert(o.dropoff_node);
    }

    const double speed_factor = 1.0;
    const double seconds_per_minute = 60.0;

    for(int start_node : pois) {
        std::vector<double> dists = graph.get_dijkstra_partial(start_node, pois);
        for(int end_node : pois) {
            if (dists.size() > end_node && dists[end_node] < std::numeric_limits<double>::max()) {
                double travel_time = dists[end_node] / speed_factor * seconds_per_minute;
                time_matrix[start_node][end_node] = std::max(30.0, travel_time);
            } else {
                double direct_dist = graph.calculate_distance(start_node, end_node);
                double travel_time = direct_dist / speed_factor * seconds_per_minute;
                time_matrix[start_node][end_node] = std::max(30.0, travel_time);
            }
        }
    }
}

double DeliveryScheduler::get_travel_time(int u, int v) const {
    if (u == v) return 0.0;
    if (time_matrix.count(u) && time_matrix.at(u).count(v)) {
        return time_matrix.at(u).at(v);
    }
    double distance = graph.calculate_distance(u, v);
    return std::max(30.0, distance * 60.0);
}

std::vector<std::vector<int>> DeliveryScheduler::cluster_orders_kmeans(int k) {
    std::vector<std::vector<int>> clusters(k);
    if(all_orders.empty()) return clusters;
    
    if(k >= (int)all_orders.size()) {
        for(size_t i=0; i<all_orders.size(); ++i) clusters[i].push_back(i);
        return clusters;
    }

    struct Point { double lat, lon; };
    std::vector<Point> centroids;
    std::vector<int> indices(all_orders.size());
    std::iota(indices.begin(), indices.end(), 0);
    std::shuffle(indices.begin(), indices.end(), rng);
    
    for(int i=0; i<k; ++i) {
        auto n = graph.get_node(all_orders[indices[i]].pickup_node);
        centroids.push_back({n.latitude, n.longitude});
    }

    for(int iter=0; iter<10; ++iter) {
        for(auto& c : clusters) c.clear();
        for(size_t i=0; i<all_orders.size(); ++i) {
            auto n = graph.get_node(all_orders[i].pickup_node);
            double min_d = std::numeric_limits<double>::max();
            int best_c = 0;
            for(int c=0; c<k; ++c) {
                double d = std::pow(n.latitude - centroids[c].lat, 2) + 
                           std::pow(n.longitude - centroids[c].lon, 2);
                if(d < min_d) { min_d = d; best_c = c; }
            }
            clusters[best_c].push_back(i);
        }
        for(int c=0; c<k; ++c) {
            if(clusters[c].empty()) continue;
            double sl=0, slo=0;
            for(int idx : clusters[c]) {
                auto n = graph.get_node(all_orders[idx].pickup_node);
                sl += n.latitude;
                slo += n.longitude;
            }
            centroids[c] = { sl/clusters[c].size(), slo/clusters[c].size() };
        }
    }
    return clusters;
}

// CRITICAL FIX: Improved Greedy Solver with Proper State Tracking
DriverRoute DeliveryScheduler::solve_trp_greedy(int driver_id, const std::vector<int>& order_indices) {
    DriverRoute route;
    route.driver_id = driver_id;
    route.path_node_ids.push_back(depot_node);

    if(order_indices.empty()) {
        route.total_metric_score = 0;
        return route;
    }

    // CRITICAL FIX: Track order states properly
    struct OrderState {
        int state; // 0: needs pickup, 1: picked up (needs dropoff), 2: completed
        bool is_active; // whether order is still being processed
    };
    
    std::map<int, OrderState> order_states;
    std::vector<int> remaining_orders = order_indices; // Orders not yet completed
    
    for(int idx : order_indices) {
        order_states[idx] = {0, true};
        route.order_ids.push_back(all_orders[idx].id);
    }

    int curr_node = depot_node;
    double accumulated_time = 0.0;
    double sum_completion_times = 0.0;
    int safe_guard = 0;

    while(!remaining_orders.empty() && safe_guard++ < (int)all_orders.size() * 4) {
        int best_order = -1;
        int best_target = -1;
        bool is_pickup = false;
        double min_score = std::numeric_limits<double>::max();

        // CRITICAL FIX: Only consider valid moves (pickup before dropoff)
        for(int idx : remaining_orders) {
            const OrderState& state = order_states[idx];
            int candidate_target = -1;
            bool candidate_is_pickup = false;

            if(state.state == 0) { 
                // Order needs pickup
                candidate_target = all_orders[idx].pickup_node; 
                candidate_is_pickup = true; 
            }
            else if (state.state == 1) { 
                // Order needs dropoff (and has been picked up)
                candidate_target = all_orders[idx].dropoff_node; 
                candidate_is_pickup = false; 
            }

            if(candidate_target != -1) {
                double travel = get_travel_time(curr_node, candidate_target);
                
                if(travel >= 1e9) continue; 

                // Modified scoring: prioritize completing orders and maintain pickup-before-dropoff
                double trp_cost = travel;
                
                // Prefer pickups when we have many orders to complete
                if(candidate_is_pickup) {
                    trp_cost *= (1.0 - 0.1 * remaining_orders.size()); // Slight preference for pickups
                } else {
                    trp_cost *= 0.8; // Strong preference for dropoffs to complete orders
                }
                
                if(trp_cost < min_score) {
                    min_score = trp_cost; 
                    best_target = candidate_target; 
                    best_order = idx; 
                    is_pickup = candidate_is_pickup;
                }
            }
        }

        if(best_order != -1) {
            // Add path to route
            std::vector<int> segment = graph.get_astar_path(curr_node, best_target);
            
            if(segment.size() > 1) {
                route.path_node_ids.insert(route.path_node_ids.end(), segment.begin()+1, segment.end());
            }
            
            double step_time = get_travel_time(curr_node, best_target);
            accumulated_time += step_time;
            curr_node = best_target;

            // CRITICAL FIX: Update order state properly
            if(is_pickup) {
                order_states[best_order].state = 1; // Mark as picked up
            } else { 
                order_states[best_order].state = 2; // Mark as completed
                order_states[best_order].is_active = false;
                
                // Remove from remaining orders
                auto it = std::find(remaining_orders.begin(), remaining_orders.end(), best_order);
                if(it != remaining_orders.end()) {
                    remaining_orders.erase(it);
                }
                
                sum_completion_times += accumulated_time; 
            }
        } else {
            // No valid move found - emergency completion
            // Force complete orders that are picked up but not dropped off
            bool forced_move = false;
            for(int idx : remaining_orders) {
                if(order_states[idx].state == 1) {
                    std::vector<int> segment = graph.get_astar_path(curr_node, all_orders[idx].dropoff_node);
                    if(segment.size() > 1) {
                        route.path_node_ids.insert(route.path_node_ids.end(), segment.begin()+1, segment.end());
                    }
                    double step_time = get_travel_time(curr_node, all_orders[idx].dropoff_node);
                    accumulated_time += step_time;
                    curr_node = all_orders[idx].dropoff_node;
                    sum_completion_times += accumulated_time;
                    
                    // Remove from remaining
                    auto it = std::find(remaining_orders.begin(), remaining_orders.end(), idx);
                    if(it != remaining_orders.end()) {
                        remaining_orders.erase(it);
                    }
                    forced_move = true;
                    break;
                }
            }
            
            // If still stuck, break
            if(!forced_move) break;
        }
    }
    
    route.total_metric_score = sum_completion_times;
    return route;
}

// CRITICAL FIX: Improved evaluation that ensures pickup before dropoff
double DeliveryScheduler::evaluate_alns_solution(const ALNSSolution& sol) const {
    double total_latency = 0.0;
    
    for (int d = 0; d < num_drivers; ++d) {
        const auto& route_nodes = sol.routes[d];
        const auto& assigned_indices = sol.order_assignments[d];
        
        if(route_nodes.empty()) continue;
        
        // Track which orders have been picked up
        std::map<int, bool> order_picked_up;
        for(int idx : assigned_indices) {
            order_picked_up[idx] = false;
        }
        
        double current_time = 0.0;
        int prev_node = depot_node;
        
        for(size_t i = 1; i < route_nodes.size(); ++i) {
            int current_node = route_nodes[i];
            current_time += get_travel_time(prev_node, current_node);
            prev_node = current_node;
            
            // Check for pickups
            for(int idx : assigned_indices) {
                if(!order_picked_up[idx] && all_orders[idx].pickup_node == current_node) {
                    order_picked_up[idx] = true;
                }
            }
            
            // Check for dropoffs (only count if pickup was done)
            for(int idx : assigned_indices) {
                if(order_picked_up[idx] && all_orders[idx].dropoff_node == current_node) {
                    total_latency += current_time;
                    order_picked_up[idx] = false; // Mark as delivered to avoid double counting
                }
            }
        }
        
        // Penalty for orders that were assigned but not delivered
        for(int idx : assigned_indices) {
            if(order_picked_up[idx]) { // Was picked up but not dropped off
                total_latency += 1e6; // Large penalty
            }
        }
    }
    
    return total_latency;
}

void DeliveryScheduler::alns_destroy(ALNSSolution& sol, std::vector<int>& removed, int count) {
    std::vector<std::pair<int, int>> flat_orders;
    for(int d=0; d<num_drivers; ++d) {
        for(int idx : sol.order_assignments[d]) flat_orders.push_back({d, idx});
    }
    if(flat_orders.empty()) return;
    
    std::shuffle(flat_orders.begin(), flat_orders.end(), rng);
    
    for(int i=0; i<count && i<(int)flat_orders.size(); ++i) {
        int d = flat_orders[i].first;
        int idx = flat_orders[i].second;
        auto& vec = sol.order_assignments[d];
        vec.erase(std::remove(vec.begin(), vec.end(), idx), vec.end());
        removed.push_back(idx);
        sol.routes[d].clear(); 
    }
}

// CRITICAL FIX: Improved ALNS repair to maintain feasibility
void DeliveryScheduler::alns_repair(ALNSSolution& sol, const std::vector<int>& removed) {
    for(int idx : removed) {
        int best_driver = -1;
        double best_cost = std::numeric_limits<double>::max();
        
        // Find the best driver to assign this order to
        for(int d = 0; d < num_drivers; ++d) {
            // Create temporary assignment to evaluate cost
            std::vector<int> temp_assignments = sol.order_assignments[d];
            temp_assignments.push_back(idx);
            
            // Evaluate the cost of this assignment
            DriverRoute temp_route = solve_trp_greedy(d, temp_assignments);
            double cost = temp_route.total_metric_score;
            
            if(cost < best_cost) {
                best_cost = cost;
                best_driver = d;
            }
        }
        
        if(best_driver != -1) {
            sol.order_assignments[best_driver].push_back(idx);
            sol.routes[best_driver].clear(); // Mark for recomputation
        }
    }
    
    // Recompute all routes
    for(int d = 0; d < num_drivers; ++d) {
        if(!sol.order_assignments[d].empty()) {
            DriverRoute r = solve_trp_greedy(d, sol.order_assignments[d]);
            sol.routes[d] = r.path_node_ids;
        } else {
            sol.routes[d] = {depot_node}; // Empty route - just depot
        }
    }
}

nlohmann::json DeliveryScheduler::run_alns_strategy(double time_limit) {
    auto start = std::chrono::high_resolution_clock::now();
    ALNSSolution curr_sol;
    curr_sol.routes.resize(num_drivers);
    curr_sol.order_assignments.resize(num_drivers);
    
    // Initial assignment: round-robin
    for(size_t i=0; i<all_orders.size(); ++i) {
        curr_sol.order_assignments[i % num_drivers].push_back(i);
    }
    
    // Build initial routes
    std::vector<int> dummy;
    alns_repair(curr_sol, dummy);
    curr_sol.total_cost = evaluate_alns_solution(curr_sol);
    
    ALNSSolution best_sol = curr_sol;
    double temp = 100.0;
    int iterations = 0;
    
    while(true) {
        auto now = std::chrono::high_resolution_clock::now();
        if(std::chrono::duration<double>(now-start).count() > time_limit) break;
        
        ALNSSolution neighbor = curr_sol;
        std::vector<int> removed;
        
        // Destroy and repair
        alns_destroy(neighbor, removed, std::max(1, (int)(all_orders.size()*0.15)));
        alns_repair(neighbor, removed);
        neighbor.total_cost = evaluate_alns_solution(neighbor);
        
        double delta = neighbor.total_cost - curr_sol.total_cost;
        if(delta < 0 || std::uniform_real_distribution<>(0,1)(rng) < std::exp(-delta/temp)) {
            curr_sol = neighbor;
            if(curr_sol.total_cost < best_sol.total_cost) {
                best_sol = curr_sol;
            }
        }
        
        temp *= 0.995;
        iterations++;
    }
    
    nlohmann::json assignments = nlohmann::json::array();
    for(int i=0; i<num_drivers; ++i) {
        nlohmann::json j;
        j["driver_id"] = i;
        j["route"] = best_sol.routes[i]; 
        std::vector<int> o_ids; 
        for(int idx : best_sol.order_assignments[i]) {
            o_ids.push_back(all_orders[idx].id);
        }
        j["order_ids"] = o_ids;
        assignments.push_back(j);
    }
    
    nlohmann::json out;
    out["assignments"] = assignments;
    out["metrics"]["total_delivery_time_s"] = best_sol.total_cost;
    return out;
}

nlohmann::json DeliveryScheduler::run_heuristic_strategy() {
    auto clusters = cluster_orders_kmeans(num_drivers);
    nlohmann::json assignments = nlohmann::json::array();
    double total = 0.0;
    
    for(int i=0; i<num_drivers; ++i) {
        DriverRoute r = solve_trp_greedy(i, clusters[i]);
        nlohmann::json j;
        j["driver_id"] = i;
        j["route"] = r.path_node_ids;
        j["order_ids"] = r.order_ids;
        assignments.push_back(j);
        total += r.total_metric_score;
    }
    
    nlohmann::json out;
    out["assignments"] = assignments;
    out["metrics"]["total_delivery_time_s"] = total;
    return out;
}

nlohmann::json DeliveryScheduler::compute_schedule(const nlohmann::json& query) {
    depot_node = query.value("depot_node", 0);
    all_orders.clear();
    int ctr=0;
    
    if(query.contains("orders")) {
        for(const auto& o : query["orders"]) {
            Order ord; 
            ord.id = o["order_id"]; 
            ord.pickup_node = o["pickup"]; 
            ord.dropoff_node = o["dropoff"]; 
            ord.original_index = ctr++;
            all_orders.push_back(ord);
        }
    }
    
    num_drivers = 1;
    if(query.contains("fleet")) {
        if (query["fleet"].contains("num_delievery_guys")) 
            num_drivers = query["fleet"]["num_delievery_guys"];
        else if(query["fleet"].contains("num_delivery_guys")) 
            num_drivers = query["fleet"]["num_delivery_guys"];
    }
    
    build_time_matrix();
    
    if(all_orders.size() <= 105) {
        return run_alns_strategy(5.0);
    } else {
        return run_heuristic_strategy();
    }
}