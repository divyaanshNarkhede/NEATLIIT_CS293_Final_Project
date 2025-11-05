#include <iostream>
#include <fstream>
#include <string>
#include "Graph.hpp"

int main(int argc, char* argv[]) {
    if (argc < 4) {
        std::cerr << "Usage: " << argv[0]
                  << " <graph.json> <queries.json> <output.json>" << std::endl;
        return 1;
    }

    const std::string graphPath = argv[1];
    const std::string queryPath = argv[2];
    const std::string outputPath = argv[3];

    json graphJson;
    json queryJson;

    // --- Load Graph JSON ---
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

    // --- Load Queries JSON ---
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

    // --- Prepare Output JSON ---
    json output;
    if (queryJson.contains("meta")) {
        output["meta"] = queryJson["meta"];
    }
    output["responses"] = json::array();

    if (!queryJson.contains("events")) {
        std::cerr << "Queries JSON is missing an 'events' array." << std::endl;
        return 1;
    }

    // --- Process Each Event ---
    for (const auto& event : queryJson["events"]) {
        if (!event.contains("type")) {
            json error;
            error["error"] = "Missing event type";
            output["responses"].push_back(error);
            continue;
        }

        const std::string type = event["type"];
        try {
            if (type == "shortest_path") {
                output["responses"].push_back(graph.shortestpath(event));
            } 
            else if (type == "knn") {
                output["responses"].push_back(graph.knn(event));
            } 
            else if (type == "remove_edge" || type == "modify_edge") {
                json result = graph.handleupdate(event);
                result["type"] = type;
                if (event.contains("edge_id")) {
                    result["edge_id"] = event["edge_id"];
                }
                output["responses"].push_back(result);
            }
            else {
                json error;
                if (event.contains("id")) error["id"] = event["id"];
                error["type"] = type;
                error["error"] = "Unsupported query type";
                output["responses"].push_back(error);
            }
        } catch (const std::exception& ex) {
            json error;
            error["type"] = type;
            error["error"] = std::string("Exception: ") + ex.what();
            output["responses"].push_back(error);
        }
    }

    // --- Write to Output File ---
    try {
        std::ofstream outFile(outputPath);
        if (!outFile) {
            std::cerr << "Unable to open output file for writing: " << outputPath << std::endl;
            return 1;
        }
        outFile << output.dump(2);
        outFile.close();
        std::cout << "Output written to: " << outputPath << std::endl;
    } catch (const std::exception& ex) {
        std::cerr << "Failed to write output file: " << ex.what() << std::endl;
        return 1;
    }

    return 0;
}
