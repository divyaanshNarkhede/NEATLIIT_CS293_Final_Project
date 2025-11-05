#include <iostream>
#include <fstream>
#include <string>
#include "Graph.hpp" // Contains both Graph and KShortestpaths class definitions

static void usage(const char* progName) {
    std::cerr << "Usage: " << progName << " <graph.json> <queries.json> <output.json>" << std::endl;
}

int main(int argc, char* argv[]) {
    if (argc < 4) {
        usage(argv[0]);
        return 1;
    }

    const std::string graphPath = argv[1];
    const std::string queryPath = argv[2];
    const std::string outputPath = argv[3];

    json graphJson;
    json queryJson;

    try {
        std::ifstream graphFile(graphPath);
        if (!graphFile) {
            std::cerr << "Unable to open graph file: " << graphPath << std::endl;
            return 1;
        }
        graphFile >> graphJson;
    } catch (const std::exception& ex) {
        std::cerr << "Failed to parse graph file: " << ex.what() << std::endl;
        return 1;
    }

    Graph graph(graphJson);
    
    // --- FIX 1: Instantiate the KShortestpaths solver ---
    KShortestpaths ksp_solver(graph); 

    try {
        std::ifstream queryFile(queryPath);
        if (!queryFile) {
            std::cerr << "Unable to open queries file: " << queryPath << std::endl;
            return 1;
        }
        queryFile >> queryJson;
    } catch (const std::exception& ex) {
        std::cerr << "Failed to parse queries file: " << ex.what() << std::endl;
        return 1;
    }

    if (!queryJson.contains("events") || !queryJson["events"].is_array()) {
        std::cerr << "Queries JSON is missing an 'events' array." << std::endl;
        return 1;
    }

    json output;
    if (queryJson.contains("meta")) {
        output["meta"] = queryJson["meta"];
    }
    output["responses"] = json::array();

    for (const auto& event : queryJson["events"]) {
        if (!event.contains("type")) {
            json error;
            if (event.contains("id")) {
                error["id"] = event["id"];
            }
            error["error"] = "Missing event type";
            output["responses"].push_back(error);
            continue;
        }

        const std::string type = event["type"];
        
        // --- FIX 2: Modified logic block to call the correct solver ---
        if (type == "k_shortest_paths" || type == "kshortestpaths") {
            // Now calls your correct KShortestpaths (Yen's) solver
            output["responses"].push_back(ksp_solver.computepaths(event));
        
        } else if (type == "k_shortest_paths_heuristic") {
            // Still calls the old heuristic if specified
            output["responses"].push_back(graph.k_shortest_paths_heuristic(event));
        
        } else if (type == "approx_shortest_path") {
            output["responses"].push_back(graph.approx_shortest_path(event));
        } else if (type == "remove_edge" || type == "modify_edge") {
            json result;
            if (event.contains("id")) {
                result["id"] = event["id"];
            }
            result["type"] = type;
            result["error"] = "Dynamic edge updates are not supported in this Phase-2 runner.";
            output["responses"].push_back(result);
        } else {
            json error;
            if (event.contains("id")) {
                error["id"] = event["id"];
            }
            error["type"] = type;
            error["error"] = "Unsupported query type for Phase-2";
            output["responses"].push_back(error);
        }
    }

    try {
        std::ofstream outFile(outputPath);
        if (!outFile) {
            std::cerr << "Unable to open output file: " << outputPath << std::endl;
            return 1;
        }
        outFile << output.dump(2) << std::endl;
    } catch (const std::exception& ex) {
        std::cerr << "Failed to write output file: " << ex.what() << std::endl;
        return 1;
    }

    std::cout << output.dump(2) << std::endl;
    return 0;
}