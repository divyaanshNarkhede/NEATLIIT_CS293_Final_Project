#include <iostream>
#include <fstream>
#include <string>
#include <exception>
#include "json.hpp"
#include "Graph.hpp"

using json = nlohmann::json;

int main(int argc, char* argv[]) {
    if (argc < 4) {
        std::cerr << "Usage: " << argv[0] << " <graph> <query> <output>" << std::endl;
        return 1;
    }

    std::string graphPath = argv[1];
    std::string queryPath = argv[2];
    std::string outputPath = argv[3];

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
    
    Graph graph(graphJson);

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

    json outputJson;
    if (queryJson.contains("orders") || queryJson.contains("depot_node")) {
        DeliveryScheduler scheduler(graph);
        outputJson = scheduler.compute_schedule(queryJson);
    } else {
        outputJson["responses"] = json::array();
    }

    std::ofstream out(outputPath);
    if (!out) {
        std::cerr << "Failed to open output file: " << outputPath << std::endl;
        return 1;
    }
    out << outputJson.dump(2);
    
    return 0;
}
