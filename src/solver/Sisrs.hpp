#pragma once

#include <random>
#include <memory>

#include "solver/CustomerSorting.hpp"
#include "model/Solution.hpp"
#include "model/ProblemInstance.hpp"
#include "io/OutputWriter.hpp"
#include "io/ConfigReader.hpp"


// Simulated-annealing solver using a ruin-and-recreate neighborhood.
class Sisrs {
private:
    // --- SA metaheuristic parameters

    // Number of iterations
    int n_iter = 50000;

    // Starting temperature
    double t_0 = 50.0;

    // Final temperature
    double t_f = 0.01;

    // Cooling constant
    double cooling = pow(t_f / t_0, 1.0 / n_iter);

    // --- Other constants

    // Maximal number of removed customers from a single path
    int max_cardinality = 10;

    // Average number of removed customers
    int average_removed = 10;

    // Split procedure choice probability
    float alpha = 0.5f;

    // Split string removal parameter
    float beta = 0.01f;

    // Recreate blink rate - only two decimal places are taken into account
    float gamma = 0.01f;

    // Shaw parameter
    float shaw = 0.3f;

    // Omega parameter - weight of distance in the acceptance criterion
    float omega = 0.00001f;

    // RNG
    std::minstd_rand gen;

    // Instance that is being solved
    ProblemInstance &problem;

    // Customer sorter used by recreate
    std::unique_ptr<CustomerSorting> sorting;

    // BEST_FREQ dynamic sort data
    std::vector<double> best_freq_counts;  // per-node frequency in best solutions
    double best_freq_decay = 0.7;          // decay factor (1.0 = raw count, no decay)
    double best_freq_start_pct = 0.05;     // start counting after 5% of iterations
    bool use_best_freq = false;            // true when BEST_FREQ has non-zero weight
    int best_freq_saved_weight = 0;        // original weight, zeroed during warmup

    // Print progress to stdout during the search
    bool is_verbose = false;

    ConfigReader config;

    // Applies parameter values loaded from config onto the fields above
    void setupParameters();

    // Returns a substring from a string that contains element on the desired position
    std::vector<int> randomSubstringIncluding(const std::vector<int> &input_string, int output_length, int must_include_index);

    // Returns a starting index of a random substring of desired length
    int randomSubstringStart(int full_length, int substring_length);

    // Returns a starting index of a random substring of desired length, including element on defined index
    int randomSubstringStartIncluding(int full_length, int substring_length, int must_include_index);

    // Builds the starting solution: one empty depot->depot route per vehicle,
    // with all non-depot customers placed in absent_customers for recreate() to insert.
    std::unique_ptr<Solution> createInitialSolution() const;

    // Removes strings of customers from routes near a random seed.
    // If no active customers are found, returns without removing anything.
    void ruin();

    // Reinserts absent customers into routes at lowest-cost feasible positions.
    bool recreate();

    void maximizeScore(int n_iterations);

    // --- Logs

    // Which sorting recreate used in the current iteration
    std::string last_sorting;

    // Store the parameters
    nlohmann::json logParameters();



public:
    // Best discovered solution
    std::unique_ptr<Solution> sol_best;

    // Current solution
    std::unique_ptr<Solution> sol_current;

    // Neighbor solution of current
    std::unique_ptr<Solution> sol_neighbor;

    // Problem instance which is being solved
    Sisrs(ProblemInstance &p, const std::string &config_path, bool is_verbose = false);

    // False when the configuration file could not be read
    bool configLoaded() const { return config.loaded; }

    // Simulated annealing metaheuristic
    void localSearch();

    // Output writer
    OutputWriter output;

    // Store final solution and its statistics into json file
    bool saveJson(const std::string &path, float duration);
};