#include <iostream>
#include <fstream>
#include <string>
#include <exception>
#include "json.hpp" // Required for json usage
#include "Graph.hpp"

// Define the alias for convenience matching previous code usage
using json = nlohmann::json;

int main(int argc, char* argv[]) {
    // Ensure correct number of arguments
    if (argc < 4) {
        std::cerr << "Usage: " << argv[0] << " <graph> <query> <output>" << std::endl;
        return 1;
    }

    std::string graphPath = argv[1];
    std::string queryPath = argv[2];
    std::string outputPath = argv[3];

    // 1. Load Graph Data
    std::ifstream graphFile(graphPath);
    if (!graphFile) {
        std::cerr << "Failed to open graph file: " << graphPath << std::endl;
        return 1;
    }

    json graphJson;
    try { 
        graphFile >> graphJson; 
    } catch (const std::exception& e) {
        std::cerr << "Failed to parse graph file: " << e.what() << std::endl;
        return 1;
    }
    
    // Initialize Graph object
    Graph graph(graphJson);

    // 2. Load Query Data
    std::ifstream queryFile(queryPath);
    if (!queryFile) {
        std::cerr << "Failed to open query file: " << queryPath << std::endl;
        return 1;
    }

    json queryJson;
    try { 
        queryFile >> queryJson; 
    } catch (const std::exception& e) {
        std::cerr << "Failed to parse query file: " << e.what() << std::endl;
        return 1;
    }

    // 3. Process Schedule
    json outputJson;
    // Check for "orders" or at least a "depot_node" to attempt scheduling
    if (queryJson.contains("orders") || queryJson.contains("depot_node")) {
        DeliveryScheduler scheduler(graph);
        outputJson = scheduler.compute_schedule(queryJson);
    } else {
        // Return empty structure if query is invalid
        outputJson["responses"] = json::array();
    }

    // 4. Write Output
    std::ofstream out(outputPath);
    if (!out) {
        std::cerr << "Failed to open output file: " << outputPath << std::endl;
        return 1;
    }
    out << outputJson.dump(2);
    
    return 0;
}