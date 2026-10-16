#include "io/OutputWriter.hpp"

void OutputWriter::recordImprovement(int iteration, int vehicles, DistanceType distance, int score, const std::string &sort) {
    improvements.push_back({
        {"Iteration", iteration},
        {"Vehicles", vehicles},
        {"Distance", distance},
        {"Score", score},
        {"Sort", sort}
    });
}

void OutputWriter::recordProgress(int iteration, const Solution &current, const Solution &best) {
    iteration_progress.push_back({
        {"Iteration", iteration},
        {"CurrentScore", current.total_score},
        {"BestScore", best.total_score},
        {"CurrentCost", current.total_cost},
        {"BestCost", best.total_cost},
        {"CurrentVehicles", current.routes_count},
        {"BestVehicles", best.routes_count}
    });
}

bool OutputWriter::saveJson(const std::string &path, float duration, const Solution &best,
                            const ProblemInstance &problem, const nlohmann::json &algorithm_stats) {
    nlohmann::json output_json;
    output_json["Routes"] = nlohmann::json::array();

    for (int i = 0; i < best.routes.size(); ++i) {
        const Route &route = best.routes[i];

        // Unused vehicles are not reported
        if (route.customers.empty()) {
            continue;
        }

        // {}Vehicle
        nlohmann::json vehicle = {
            {"Id", i},
            {"StartLocation", problem.start_depot_index},
            {"EndLocation", problem.end_depot_index}
        };

        // Route
        nlohmann::json route_out = {
            {"Vehicle", vehicle},
            {"Stops", nlohmann::json::array()},
            {"Distance", route.cost},
            {"Score", route.score}
        };

        // []Stops, including the start and the end depot
        route_out["Stops"].push_back({{"Location", problem.start_depot_index}});
        for (int customer : route.customers) {
            route_out["Stops"].push_back({{"Location", customer}});
        }
        route_out["Stops"].push_back({{"Location", problem.end_depot_index}});

        output_json["Routes"].push_back(route_out);
    }

    output_json["SolutionStats"] = {
        {"NumberOfVehicles", best.routes_count},
        {"TotalCoveredDistance", best.total_cost},
        {"TotalScore", best.total_score},
        {"SumAllRequestsScore", problem.max_possible_score},
        {"ComputationTime", duration},
        {"Improvements", improvements}
    };

    if (track_progress) {
        output_json["SolutionStats"]["IterationProgress"] = iteration_progress;
    }

    output_json["AlgorithmStats"] = algorithm_stats;

    std::ofstream file(path);

    if (file.is_open()) {
        file << output_json.dump(4);
        file.close();
        return true;
    }
    return false;
}
