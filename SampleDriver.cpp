#include <iostream>
#include <fstream>
#include <chrono>
#include <vector>
#include <string>
#include <exception>
#include <filesystem>

#include "json.hpp"
#include "Graph.hpp"

using json = nlohmann::json;

std::string get_query_phase_category(const std::string& type) {
    if (type == "shortest_path" || type == "knn") return "Phase 1";
    if (type == "k_shortest_paths" || type == "kshortestpaths" ||
        type == "k_shortest_paths_heuristic" || type == "approx_shortest_path") return "Phase 2";
    if (type == "remove_edge" || type == "modify_edge") return "Dynamic Update";
    return "Unknown";
}

int main(int argc, char* argv[]) {
    std::string graphPath;
    std::string queryPath;
    std::string outputPath = "outputs/output.json";

    if (argc < 3) {
        std::cerr << "Usage: " << argv[0]
                  << " <graph.json> <queries.json> [output.json]" << std::endl;
        return 1;
    }

    graphPath = argv[1];
    queryPath = argv[2];

    // If output path provided, use it. Otherwise default to outputs/output_p3.json
    if (argc >= 4) {
        outputPath = argv[3];
    } else {
        std::filesystem::create_directories("outputs");
    }

    // ALWAYS ensure directory for outputPath exists
    try {
        std::filesystem::path outPath(outputPath);
        std::filesystem::path folder = outPath.parent_path();
        if (!folder.empty()) {
            std::filesystem::create_directories(folder);
        }
    } catch (const std::exception& e) {
        std::cerr << "Error creating output directory: " << e.what() << std::endl;
        return 1;
    }

    std::ifstream graphFile(graphPath);
    if (!graphFile.is_open()) {
        std::cerr << "Error: Failed to open graph file: " << graphPath << std::endl;
        return 1;
    }

    json graphJson;
    try {
        graphFile >> graphJson;
    } catch (const std::exception& e) {
        std::cerr << "Error: Failed to parse graph JSON: " << e.what() << std::endl;
        return 1;
    }
    graphFile.close();

    Graph* graphPtr = nullptr;
    try {
        graphPtr = new Graph(graphJson);
    } catch (const std::exception& e) {
        std::cerr << "Error: Graph initialization failed: " << e.what() << std::endl;
        return 1;
    }
    Graph& graph = *graphPtr;

    #ifdef PHASE2
        KShortestpaths ksp_solver(graph);
    #endif

    std::ifstream queries_file(queryPath);
    if (!queries_file.is_open()) {
        std::cerr << "Error: Failed to open queries file: " << queryPath << std::endl;
        delete graphPtr;
        return 1;
    }

    json queries_json;
    try {
        queries_file >> queries_json;
    } catch (const std::exception& e) {
        std::cerr << "Error: Failed to parse queries JSON: " << e.what() << std::endl;
        delete graphPtr;
        return 1;
    }
    queries_file.close();

    json output;
    if (queries_json.contains("meta")) output["meta"] = queries_json["meta"];

    bool hasOrders = queries_json.contains("orders") || queries_json.contains("depot_node");
    bool hasEvents = queries_json.contains("events");

    #ifdef PHASE3
    if (hasOrders) {
        try {
            auto start_time = std::chrono::high_resolution_clock::now();
            DeliveryScheduler scheduler(graph);
            output = scheduler.compute_schedule(queries_json);
            auto end_time = std::chrono::high_resolution_clock::now();
            output["processing_time"] =
                std::chrono::duration<double, std::milli>(end_time - start_time).count();
        } catch (const std::exception& e) {
            output["error"] = std::string("Phase 3 Runtime Exception: ") + e.what();
        }
    }
    else if (hasEvents) {
        output["status"] = "skipped";
        output["error"] =
            "Input Mismatch: You are running the 'phase3' binary, but provided an input file with 'events'. Phase 3 requires 'orders'.";
        output["results"] = json::array();
    }
    else {
        output["status"] = "error";
        output["error"] =
            "Invalid Input Format: Queries file must contain 'orders' for Phase 3.";
    }

    #else
    if (hasOrders) {
        output["status"] = "skipped";
        output["error"] =
            "Input Mismatch: You are running the 'phase1' or 'phase2' binary with a Phase 3 input.";
    }
    else {
        std::vector<json> results;
        auto events = hasEvents ? queries_json["events"] : json::array();

        if (!hasEvents) output["warning"] = "No 'events' section; using empty list.";

        for (const auto& query : events) {
            auto start_time = std::chrono::high_resolution_clock::now();
            json result;
            bool handled = false;

            if (!query.contains("type")) {
                result["error"] = "Invalid Query: Missing 'type'.";
                if (query.contains("id")) result["id"] = query["id"];
                results.push_back(result);
                continue;
            }

            std::string type = query["type"];

            try {
                #ifdef PHASE1
                if (type == "shortest_path") {
                    result = graph.shortestpath(query);
                    handled = true;
                }
                else if (type == "knn") {
                    result = graph.knn(query);
                    handled = true;
                }
                else if (type == "remove_edge" || type == "modify_edge") {
                    result = graph.handleupdate(query);
                    result["type"] = type;
                    if (query.contains("id")) result["id"] = query["id"];
                    handled = true;
                }
                #endif

                #ifdef PHASE2
                if (type == "k_shortest_paths" || type == "kshortestpaths") {
                    result = ksp_solver.computepaths(query);
                    handled = true;
                }
                else if (type == "k_shortest_paths_heuristic") {
                    result = graph.k_shortest_paths_heuristic(query);
                    handled = true;
                }
                else if (type == "approx_shortest_path") {
                    result = graph.approx_shortest_path(query);
                    handled = true;
                }
                else if (type == "remove_edge" || type == "modify_edge") {
                    result["error"] =
                        "Dynamic edge updates are not supported in Phase 2.";
                    result["type"] = type;
                    handled = true;
                }
                #endif

                if (!handled) {
                    std::string queryCat = get_query_phase_category(type);

                    #ifdef PHASE1
                    if (queryCat == "Phase 2") {
                        result["error"] =
                            "Phase Mismatch: Query belongs to Phase 2. Run with ./phase2";
                    } else {
                        result["error"] = "Unsupported query type for Phase 1: " + type;
                    }
                    #endif

                    #ifdef PHASE2
                    if (queryCat == "Phase 1") {
                        result["error"] =
                            "Phase Mismatch: Query belongs to Phase 1. Run with ./phase1";
                    } else {
                        result["error"] = "Unsupported query type for Phase 2: " + type;
                    }
                    #endif

                    if (queryCat == "Unknown") {
                        result["error"] = "Unknown query type: " + type;
                    }
                }

            } catch (const std::exception& ex) {
                result["error"] = std::string("Runtime Exception: ") + ex.what();
            } catch (...) {
                result["error"] =
                    "Unknown Critical Error occurred during query processing.";
            }

            if (query.contains("id") && !result.contains("id"))
                result["id"] = query["id"];

            auto end_time = std::chrono::high_resolution_clock::now();
            result["processing_time"] =
                std::chrono::duration<double, std::milli>(end_time - start_time).count();

            results.push_back(result);
        }
        output["results"] = results;
    }
    #endif

    std::ofstream output_file(outputPath);
    if (!output_file.is_open()) {
        std::cerr << "Error: Failed to open output file: " << outputPath << std::endl;
        delete graphPtr;
        return 1;
    }

    output_file << output.dump(4) << std::endl;
    output_file.close();

    delete graphPtr;
    return 0;
}
