#include "solver/CustomerSorting.hpp"
#include "util/Logging.hpp"
#include <algorithm>
#include <cmath>
#include <iterator>

const std::vector<std::string> CustomerSorting::SortAlgorithmNames = {
#define X(name) #name,
    SORT_ALGO_LIST
#undef X
};

std::vector<int> CustomerSorting::weightsFromNames(const nlohmann::json &obj, int default_val) {
    std::vector<int> w(SORT_ALGO_COUNT, default_val);
    for (auto &[name, val] : obj.items()) {
        bool found = false;
        for (int i = 0; i < SORT_ALGO_COUNT; i++) {
            if (SortAlgorithmNames[i] == name) {
                w[i] = val.get<int>();
                found = true;
                break;
            }
        }
        if (!found) {
            LOGB("Unknown sort name in weights: \"" << name << "\", skipping");
        }
    }
    return w;
}


// Weights used when the configuration does not give any, in the order of SORT_ALGO_LIST (the values of config.json)
constexpr int DEFAULT_WEIGHTS[] = {
    18, // RANDOM
    0,  // DEMAND
    0,  // FAR
    1,  // CLOSE_PICKUP
    1,  // CLOSE_DELIVERY
    1,  // TW_WIDTH
    1,  // TW_START
    1,  // TW_END
    1,  // PD_DIST
    18, // SCORE
    1,  // CLOSE_START
    0,  // CLOSE_END
    1,  // KNN_2
    1,  // KNN_5
    1,  // SCORE_DEMAND
    6   // BEST_FREQ
};
static_assert(std::size(DEFAULT_WEIGHTS) == SORT_ALGO_COUNT, "DEFAULT_WEIGHTS must have one entry per sort");

CustomerSorting::CustomerSorting(std::minstd_rand &gen_ref)
    : weights(std::begin(DEFAULT_WEIGHTS), std::end(DEFAULT_WEIGHTS)), dist_sort(weights.begin(), weights.end()), gen(gen_ref) {
}

SortAlgorithm CustomerSorting::pickAlgorithm() {
    return static_cast<SortAlgorithm>(dist_sort(gen));
}

void CustomerSorting::sortCustomers(
    std::vector<int> &customers,
    const ProblemInstance &problem,
    std::string &last_sorting) {
    SortAlgorithm algo = pickAlgorithm();
    last_sorting = SortAlgorithmNames[algo];

    switch (algo) {
        case RANDOM:
            // Direct shuffle, no ranking needed
            std::shuffle(customers.begin(), customers.end(), gen);
            break;
        case BEST_FREQ:
            if (best_freq_active && best_freq_counts) {
                std::sort(customers.begin(), customers.end(), [this](int a, int b) {
                    return (*best_freq_counts)[a] > (*best_freq_counts)[b]; // descending
                });
            } else {
                std::shuffle(customers.begin(), customers.end(), gen); // no data yet → random
            }
            break;
        default:
            if (ranks_precomputed) {
                // Base algorithm with precomputed ranks (hot path)
                sortByPrecomputed(customers, algo);
            } else {
                // Base algorithm without precomputation (cold path, before precomputeRanks)
                std::sort(customers.begin(), customers.end(), getComparator(algo, problem));
            }
            break;
    }
}


bool CustomerSorting::shouldWalkGlobalOrder(int n) const {
    return n * std::log2(std::max(n, 2)) > total_customers;
}

std::vector<int> CustomerSorting::getWeights() const {
    return weights;
}

void CustomerSorting::setWeights(const std::vector<int> &new_weights) {
    weights = new_weights;
    if (weights.size() > SORT_ALGO_COUNT) {
        LOGB("Ignoring extra sort weights: " << weights.size() << " given, " << SORT_ALGO_COUNT << " sorts exist");
        weights.resize(SORT_ALGO_COUNT);
    }
    dist_sort = std::discrete_distribution<int>(weights.begin(), weights.end());
}

std::function<bool(int, int)> CustomerSorting::getComparator(SortAlgorithm algo, const ProblemInstance &problem) {
    switch (algo) {
        case DEMAND:
            return [&problem](int a, int b) {
                return problem.nodes[a].demand > problem.nodes[b].demand;
            };

        case FAR:
            return [&problem](int a, int b) {
                return problem.distance_matrix[problem.start_depot_index][a] >
                       problem.distance_matrix[problem.start_depot_index][b];
            };

        case CLOSE_START:
        case CLOSE_PICKUP:  // filtering by node type is handled in recreate()
        case CLOSE_DELIVERY:
            return [&problem](int a, int b) {
                return problem.distance_matrix[problem.start_depot_index][a] <
                       problem.distance_matrix[problem.start_depot_index][b];
            };
        case CLOSE_END:
            return [&problem](int a, int b) {
                return problem.distance_matrix[problem.end_depot_index][a] <
                       problem.distance_matrix[problem.end_depot_index][b];
            };

        case TW_WIDTH:
            return [&problem](int a, int b) {
                return (problem.nodes[a].service_end - problem.nodes[a].service_start) <
                       (problem.nodes[b].service_end - problem.nodes[b].service_start);
            };

        case TW_START:
            return [&problem](int a, int b) {
                return problem.nodes[a].service_start < problem.nodes[b].service_start;
            };

        case TW_END:
            return [&problem](int a, int b) {
                return problem.nodes[a].service_end > problem.nodes[b].service_end;
            };

        case PD_DIST:
            return [&problem](int a, int b) {
                // Skip delivery nodes (demand < 0)
                if (problem.nodes[a].isDelivery()) return false;
                if (problem.nodes[b].isDelivery()) return true;
                return problem.distance_matrix[a][problem.nodes[a].delivery_sibling] >
                       problem.distance_matrix[b][problem.nodes[b].delivery_sibling];
            };

        case SCORE:
            return [&problem](int a, int b) {
                return problem.nodes[a].score > problem.nodes[b].score;
            };

        case KNN_2:
            return [&problem](int a, int b) {
                return problem.nodes[a].knn_2_dist_score > problem.nodes[b].knn_2_dist_score;
            };

        case KNN_5:
            return [&problem](int a, int b) {
                return problem.nodes[a].knn_5_dist_score > problem.nodes[b].knn_5_dist_score;
            };

        case SCORE_DEMAND:
            return [&problem](int a, int b) {
                // Use pickup node's score and demand for both pickup and delivery nodes
                int pa = problem.nodes[a].isPickup() ? a : problem.nodes[a].pickup_sibling;
                int pb = problem.nodes[b].isPickup() ? b : problem.nodes[b].pickup_sibling;
                double ratio_a = problem.nodes[pa].demand > 0
                    ? static_cast<double>(problem.nodes[pa].score) / problem.nodes[pa].demand
                    : 0.0;
                double ratio_b = problem.nodes[pb].demand > 0
                    ? static_cast<double>(problem.nodes[pb].score) / problem.nodes[pb].demand
                    : 0.0;
                return ratio_a > ratio_b;
            };

        case BEST_FREQ: // Dynamic sort, handled in sortCustomers directly
        case RANDOM:
        default:
            // RANDOM/BEST_FREQ don't compare customer properties - they use shuffle/sort in sortCustomers
            // This dummy comparator should never be called for them
            return [](int a, int b) { return false; };
    }
}

void CustomerSorting::precomputeRanks(const ProblemInstance &problem) {
    // Build list of all customer node indices (exclude depots)
    std::vector<int> all_customers;
    for (int i = 0; i < problem.dimension; ++i) {
        if (!problem.isDepot(i)) {
            all_customers.push_back(i);
        }
    }
    total_customers = all_customers.size();

    int num_algos = LAST_BASE_SORT + 1;
    global_ranks.resize(num_algos, std::vector<int>(problem.dimension, 0));
    global_sorted_order.resize(num_algos);

    // For each static criterion (skip RANDOM = 0)
    for (int algo_i = 1; algo_i <= LAST_BASE_SORT; ++algo_i) {
        auto algo = static_cast<SortAlgorithm>(algo_i);
        std::vector<int> sorted = all_customers;
        auto comparator = getComparator(algo, problem);
        std::stable_sort(sorted.begin(), sorted.end(), comparator);

        global_sorted_order[algo_i] = sorted;
        for (int r = 0; r < static_cast<int>(sorted.size()); ++r) {
            global_ranks[algo_i][sorted[r]] = r + 1;
        }
    }

    // RANDOM: global_ranks[0] stays all zeros, global_sorted_order[0] stays empty

    ranks_precomputed = true;
}

void CustomerSorting::sortByPrecomputed(std::vector<int> &customers, SortAlgorithm algo) {
    if (algo == RANDOM) {
        std::shuffle(customers.begin(), customers.end(), gen);
        return;
    }
    int n = customers.size();
    int algo_i = static_cast<int>(algo);

    if (customer_to_route && shouldWalkGlobalOrder(n)) {
        // Walk precomputed sorted array, pick nodes that are absent (route == -1)
        const auto &sorted = global_sorted_order[algo_i];
        int write_idx = 0;
        for (int node : sorted) {
            if ((*customer_to_route)[node] == -1) {
                customers[write_idx++] = node;
            }
        }
    } else {
        // Sort by precomputed global rank (integer comparator)
        const auto &ranks = global_ranks[algo_i];
        std::sort(customers.begin(), customers.end(), [&ranks](int a, int b) {
            return ranks[a] < ranks[b];
        });
    }
}
