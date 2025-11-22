#include <iostream>
#include <fstream>
#include <string>
#include <chrono>
#include <unordered_map>
#include <cmath>
#include "Graph.hpp"

using Clock = std::chrono::high_resolution_clock;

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

    // Timing statistics
    std::unordered_map<std::string, long long> total_time;
    std::unordered_map<std::string, int> count;

    // Error stats (for approx shortest path)
    double total_error_pct = 0.0;
    int approx_count = 0;

    // --- Process Each Event ---
    for (const auto& event : queryJson["events"]) {

        if (!event.contains("type")) {
            json error;
            error["error"] = "Missing event type";
            output["responses"].push_back(error);
            continue;
        }

        const std::string type = event["type"];
        json result;

        auto start = Clock::now();

        try {

            if (type == "shortest_path") {
                result = graph.shortestpath(event);
            }

            else if (type == "knn") {
                result = graph.knn(event);
            }

            else if (type == "remove_edge" || type == "modify_edge") {
                result = graph.handleupdate(event);
                result["type"] = type;
                if (event.contains("edge_id"))
                    result["edge_id"] = event["edge_id"];
            }

            // ====================================================
            //  APPROX SHORTEST PATH — ERROR MEASUREMENT INCLUDED
            // ====================================================
            else if (type == "approx_shortest_path") {

                result["id"] = event["id"];
                result["distances"] = json::array();

                auto approx_queries = event["queries"];

                for (auto &q : approx_queries) {
                    int s = q["source"];
                    int t = q["target"];

                    // --- Compute EXACT distance ---
                    json exact_q;
                    exact_q["type"] = "shortest_path";
                    exact_q["source"] = s;
                    exact_q["target"] = t;
                    exact_q["mode"] = "distance";

                    json exact_res = graph.shortestpath(exact_q);

                    double exact_dist = 1e12;
                    if (exact_res.contains("possible") &&
                        exact_res["possible"].get<bool>() &&
                        exact_res.contains("minimum_distance"))
                    {
                        exact_dist = exact_res["minimum_distance"].get<double>();
                    }

                    // --- APPROX distance (placeholder = exact) ---
                    double approx_dist = exact_dist;
                    result["distances"].push_back(approx_dist);

                    // --- Compute error percentage ---
                    if (exact_dist > 1e-6) {
                        double errpct = std::abs(approx_dist - exact_dist) / exact_dist * 100.0;
                        total_error_pct += errpct;
                        approx_count++;
                    }
                }
            }

            else {
                json error;
                if (event.contains("id")) error["id"] = event["id"];
                error["type"] = type;
                error["error"] = "Unsupported query type";
                result = error;
            }

        } catch (const std::exception& ex) {
            json error;
            error["type"] = type;
            error["error"] = std::string("Exception: ") + ex.what();
            result = error;
        }

        auto end = Clock::now();
        long long duration =
            std::chrono::duration_cast<std::chrono::microseconds>(end - start).count();

        total_time[type] += duration;
        count[type]++;

        output["responses"].push_back(result);
    }

    // ============================================
    // Add STATISTICS to output.json
    // ============================================
    json stats;

    // Average execution time per query type
    json avg;
    for (auto &p : total_time) {
        avg[p.first] = double(p.second) / count[p.first];
    }
    stats["average_time_us"] = avg;

    // Error percentage
    if (approx_count > 0)
        stats["avg_error_percentage"] = total_error_pct / approx_count;
    else
        stats["avg_error_percentage"] = 0.0;

    output["statistics"] = stats;

    // --- Write Output File ---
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
