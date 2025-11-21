#include "Graph.hpp"

// --- Graph Member Function Implementations ---

// This delegates the API call from Graph to the dedicated solver class
json Graph::approx_shortest_path(const json& query) {
    ApproxShortestPath solver(*this);
    return solver.compute(query);
}

// --- ApproxShortestPath Class Implementation ---

ApproxShortestPath::ApproxShortestPath(Graph& G) : graph(G) {}

// Standard One-to-All Dijkstra used for precomputing distances
// If reverse_graph is true, it computes distances TO the start_node (by running on reverse edges)
std::vector<double> ApproxShortestPath::compute_dijkstra_one_to_all(int start_node, bool reverse_graph) {
    int N = graph.numnodes;
    std::vector<double> dist(N, std::numeric_limits<double>::infinity());
    
    // Min-priority queue: pairs of (distance, node_id)
    // std::greater ensures the smallest distance is at the top
    std::priority_queue<std::pair<double, int>, 
                        std::vector<std::pair<double, int>>, 
                        std::greater<std::pair<double, int>>> pq;

    if (start_node >= 0 && start_node < N) {
        dist[start_node] = 0.0;
        pq.push({0.0, start_node});
    }

    // Use the correct adjacency list based on direction
    const auto& adj = reverse_graph ? graph.revAdjList : graph.adjList;

    while (!pq.empty()) {
        double d = pq.top().first;
        int u = pq.top().second;
        pq.pop();

        // If we found a shorter path already, skip
        if (d > dist[u]) continue;

        if (adj.find(u) != adj.end()) {
            for (const auto& edge : adj.at(u)) {
                if (!edge.isActive) continue; 
                
                double weight = edge.length; 
                
                if (dist[u] + weight < dist[edge.final]) {
                    dist[edge.final] = dist[u] + weight;
                    pq.push({dist[edge.final], edge.final});
                }
            }
        }
    }
    return dist;
}

void ApproxShortestPath::initialize_landmarks(int k) {
    // If landmarks are already computed (e.g. from a previous run or constructor), skip
    if (!graph.landmarks.empty()) return;

    int N = graph.numnodes;
    k = std::min(k, N); // Safety check if graph is tiny

    // Select k random landmarks
    std::vector<int> indices(N);
    std::iota(indices.begin(), indices.end(), 0);
    
    std::random_device rd;
    std::mt19937 g(rd());
    std::shuffle(indices.begin(), indices.end(), g);

    graph.landmarks.clear();
    graph.dist_from_landmark.clear();
    graph.dist_to_landmark.clear();

    for(int i = 0; i < k; ++i) {
        graph.landmarks.push_back(indices[i]);
    }

    // Precompute distances for all landmarks
    for (int lm_id : graph.landmarks) {
        // 1. Compute distances FROM the landmark TO every other node
        graph.dist_from_landmark.push_back(compute_dijkstra_one_to_all(lm_id, false));
        
        // 2. Compute distances FROM every other node TO the landmark
        //    This is equivalent to Dijkstra on the reversed graph starting at the landmark
        graph.dist_to_landmark.push_back(compute_dijkstra_one_to_all(lm_id, true));
    }
}

json ApproxShortestPath::compute(const json& query) {
    json result;
    result["id"] = query.value("id", 0);
    result["distances"] = json::array();

    // --- FIX: Initialize landmarks if they haven't been computed yet ---
    // You can choose k (e.g., 5, or sqrt(N)). 5 is usually sufficient for basic heuristics.
    initialize_landmarks(5); 
    // -----------------------------------------------------------------

    // 1. Read Constraints
    long long time_budget_ms = query.value("time_budget_ms", 100);
    
    auto start_time = std::chrono::high_resolution_clock::now();
    
    // 2. Process Batch Queries
    if (query.contains("queries")) {
        for (const auto& q : query["queries"]) {
            try {
                // Check Time Budget
                auto current_time = std::chrono::high_resolution_clock::now();
                auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(current_time - start_time).count();
                
                if (elapsed_ms >= time_budget_ms) {
                    break; 
                }

                int source = q.value("source", -1);
                int target = q.value("target", -1);

                // Validation
                if (source < 0 || source >= graph.numnodes || target < 0 || target >= graph.numnodes) {
                    continue; 
                }

                double approx_dist = std::numeric_limits<double>::infinity();

                if (source == target) {
                    approx_dist = 0.0;
                } else {
                    // 3. Apply Landmark Heuristic (Triangle Inequality)
                    size_t num_landmarks = graph.landmarks.size();
                    
                    // Debug check (Optional)
                    // if (num_landmarks == 0) std::cerr << "Error: No landmarks generated." << std::endl;

                    for (size_t i = 0; i < num_landmarks; ++i) {
                        // Ensure we are accessing valid indices for the landmarks
                        if (i >= graph.dist_to_landmark.size() || i >= graph.dist_from_landmark.size()) break;

                        double d_u_L = graph.dist_to_landmark[i][source];   // Distance source -> Landmark
                        double d_L_v = graph.dist_from_landmark[i][target]; // Distance Landmark -> target
                        
                        if (d_u_L != std::numeric_limits<double>::infinity() && 
                            d_L_v != std::numeric_limits<double>::infinity()) {
                            
                            double total = d_u_L + d_L_v;
                            if (total < approx_dist) {
                                approx_dist = total;
                            }
                        }
                    }
                }

                // If disconnected or no path found through landmarks
                if (approx_dist == std::numeric_limits<double>::infinity()) {
                    approx_dist = -1.0; 
                }

                // 4. Format Output
                json res_obj;
                res_obj["source"] = source;
                res_obj["target"] = target;
                res_obj["approx_shortest_distance"] = approx_dist;
                
                result["distances"].push_back(res_obj);

            } catch (const std::exception& e) {
                std::cerr << "Error processing approx path sub-query: " << e.what() << std::endl;
                continue;
            }
        }
    }

    return result;
}