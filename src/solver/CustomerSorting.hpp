#pragma once

#include <vector>
#include <string>
#include <random>
#include <functional>
#include "model/ProblemInstance.hpp"
#include "lib/json.hpp"

#define SORT_ALGO_LIST \
X(RANDOM) \
X(DEMAND) \
X(FAR) \
X(CLOSE_PICKUP) \
X(CLOSE_DELIVERY) \
X(TW_WIDTH) \
X(TW_START) \
X(TW_END) \
X(PD_DIST) \
X(SCORE) \
X(CLOSE_START) \
X(CLOSE_END) \
X(KNN_2) \
X(KNN_5) \
X(SCORE_DEMAND) \
X(BEST_FREQ)

enum SortAlgorithm {
#define X(name) name,
    SORT_ALGO_LIST
#undef X
    SORT_ALGO_COUNT // for sizing
};

// Last static sort criterion with precomputed ranks (BEST_FREQ is dynamic, RANDOM needs none)
constexpr int LAST_BASE_SORT = SCORE_DEMAND;

class CustomerSorting {
public:
    CustomerSorting(std::minstd_rand &gen);

    void sortCustomers(std::vector<int> &customers, const ProblemInstance &problem, std::string &last_sorting);

    std::vector<int> getWeights() const;

    void setWeights(const std::vector<int>& new_weights);

    void precomputeRanks(const ProblemInstance &problem);
    void setCustomerToRoute(const std::vector<int> &ref) { customer_to_route = &ref; }
    void setBestFreqData(const std::vector<double> &ref) { best_freq_counts = &ref; }
    void setBestFreqActive(bool active) { best_freq_active = active; }
    bool isBestFreqActive() const { return best_freq_active; }
    static const std::vector<std::string> SortAlgorithmNames;

    // Parse a named JSON object {"RANDOM": 6, "KNN_2": 6, ...} into a weight vector.
    // Unknown names are logged and skipped. Unmentioned sorts get default_val.
    static std::vector<int> weightsFromNames(const nlohmann::json &obj, int default_val = 0);

private:
    std::vector<int> weights; // Weights for sort selection
    std::discrete_distribution<> dist_sort;
    std::minstd_rand &gen;

    // Precomputed ranking data
    std::vector<std::vector<int>> global_ranks;         // [algo][node_index] → rank 1..N
    std::vector<std::vector<int>> global_sorted_order;   // [algo] → sorted customer indices
    bool ranks_precomputed = false;
    int total_customers = 0;
    const std::vector<int> *customer_to_route = nullptr; // for sortByPrecomputed walk path
    const std::vector<double> *best_freq_counts = nullptr; // per-node frequency in best solutions
    bool best_freq_active = false; // has any best-freq data been recorded yet?

    SortAlgorithm pickAlgorithm();

    // Get comparator for a base sort algorithm (returns true if a should come before b)
    static std::function<bool(int, int)> getComparator(SortAlgorithm algo, const ProblemInstance &problem);

    // Walk O(total_customers) vs sort O(n*log2(n)) — true when walking is cheaper
    bool shouldWalkGlobalOrder(int n) const;

    // Sorts customers in-place by precomputed criterion (adaptive walk/sort)
    void sortByPrecomputed(std::vector<int> &customers, SortAlgorithm algo);
};
