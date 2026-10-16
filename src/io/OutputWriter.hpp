#pragma once

#include <string>
#include <fstream>

#include "model/Solution.hpp"
#include "model/ProblemInstance.hpp"

struct OutputWriter {
    nlohmann::json improvements = nlohmann::json::array();
    nlohmann::json iteration_progress = nlohmann::json::array();
    bool track_progress = false;
    int progress_sample_interval = 100;

    void recordImprovement(int iteration, int vehicles, DistanceType distance, int score, const std::string &sort);
    void recordProgress(int iteration, const Solution &current, const Solution &best);
    bool saveJson(const std::string &path, float duration, const Solution &best,
                  const ProblemInstance &problem, const nlohmann::json &algorithm_stats);
};
