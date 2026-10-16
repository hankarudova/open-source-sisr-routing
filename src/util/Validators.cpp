#include "util/Validators.hpp"
#include "model/ProblemInstance.hpp"
#include "model/Route.hpp"
#include "model/Solution.hpp"
#include "util/Logging.hpp"

/// Checks the consistency of incrementally calculated route score for the route.
/// @param problem instance of a problem
/// @param route route to check
/// @param caller calling function for debug
void validateRouteScore(const ProblemInstance &problem, const Route &route, const char *caller) {
    int recomputed_score = 0;
    for (int customer: route.customers) {
        recomputed_score += problem.nodes[customer].score;
    }
    if (recomputed_score != route.score) {
        LOGB(caller << " | Route score inconsistency! Computed: "
            << recomputed_score << ", Stored: " << route.score);
    }
}

/// Checks the consistency of incrementally calculated total score based on sub routes incremental scores.
/// Supposes that route is calculated correctly to differentiate between problem in total score calculation and route score calculation.
/// @param problem instance of a problem
/// @param solution solution to check
/// @param caller calling function for debug
void validateTotalScore(const ProblemInstance &problem, const Solution &solution, const char *caller) {
    int recomputed_total_score = 0;
    for (const auto &route: solution.routes) {
        recomputed_total_score += route.score;
    }
    if (recomputed_total_score != solution.total_score) {
        LOGB(caller << " | Total score inconsistency! Computed: "
            << recomputed_total_score
            << ", Stored: " << solution.total_score);
    }
}


/// Checks the consistency of incrementally calculated route cost for the route.
/// @param problem instance of a problem
/// @param route route to check
/// @param caller calling function for debug
void validateRouteCost(const ProblemInstance &problem, const Route &route, const char *caller) {
    DistanceType recomputed_cost = 0;
    if (!route.customers.empty()) {
        // Depot to first
        recomputed_cost += problem.distance_matrix[problem.start_depot_index][route.customers.front()];
        // Between customers
        for (size_t i = 0; i + 1 < route.customers.size(); ++i) {
            recomputed_cost += problem.distance_matrix[route.customers[i]][route.customers[i + 1]];
        }
        // Last to depot
        recomputed_cost += problem.distance_matrix[route.customers.back()][problem.end_depot_index];
    }
    if (std::abs(recomputed_cost - route.cost) > DISTANCE_COMPARISON_TOLERANCE) {
        LOGB(caller << " | Route cost inconsistency! Computed: "
            << recomputed_cost << ", Stored: " << route.cost);
    }
}

/// Checks the consistency of incrementally calculated total cost based on sub routes incremental costs.
/// Supposes that route is calculated correctly to differentiate between problem in total cost calculation and route cost calculation.
/// @param problem instance of a problem
/// @param solution solution to check
/// @param caller calling function for debug
void validateTotalCost(const ProblemInstance &problem, const Solution &solution, const char *caller) {
    DistanceType recomputed_total_cost = 0;
    for (const auto &route: solution.routes) {
        DistanceType route_cost = route.cost;
        recomputed_total_cost += route_cost;
    }
    if (std::abs(recomputed_total_cost - solution.total_cost) > DISTANCE_COMPARISON_TOLERANCE) {
        LOGB(caller << " | Total cost inconsistency! Computed: "
            << recomputed_total_cost << ", Stored: " << solution.total_cost);
    }
}

/// Validates route feasibility: time windows, capacity, and pickup-before-delivery
/// @param problem instance of a problem
/// @param route route to check
/// @param caller calling function for debug
void validateRouteFeasibility(const ProblemInstance &problem, const Route &route, const char *caller) {
    if (route.customers.empty()) return;

    TimeType current_time = 0;
    int current_load = 0;
    std::vector<bool> visited(problem.dimension, false);

    int prev = problem.start_depot_index;
    for (size_t i = 0; i < route.customers.size(); ++i) {
        int customer = route.customers[i];
        const Node &node = problem.nodes[customer];

        // Travel time
        current_time += problem.distance_matrix[prev][customer];

        // Time window check - arrival before window closes
        if (current_time > node.service_end + DISTANCE_COMPARISON_TOLERANCE) {
            LOGB(caller << " | TW violation at position " << i
                << " (customer " << customer << "): arrival=" << current_time
                << " > service_end=" << node.service_end);
        }

        // Wait if arrived early
        if (current_time < node.service_start) {
            current_time = node.service_start;
        }

        // Service time
        current_time += node.service_length;

        // Capacity check
        current_load += node.demand;
        if (current_load > problem.capacity) {
            LOGB(caller << " | Capacity violation at position " << i
                << " (customer " << customer << "): load=" << current_load
                << " > capacity=" << problem.capacity);
        }
        if (current_load < 0) {
            LOGB(caller << " | Negative load at position " << i
                << " (customer " << customer << "): load=" << current_load);
        }

        // Pickup-before-delivery check
        if (node.isPickup()) {
            visited[customer] = true;
        } else if (node.isDelivery()) {
            int pickup_sibling = node.pickup_sibling;
            if (!problem.isDepot(pickup_sibling) && !visited[pickup_sibling]) {
                LOGB(caller << " | Precedence violation at position " << i
                    << ": delivery " << customer << " before pickup " << pickup_sibling);
            }
        }

        prev = customer;
    }

    // Check return to depot is feasible
    current_time += problem.distance_matrix[prev][problem.end_depot_index];
    const Node &depot = problem.nodes[problem.end_depot_index];
    if (current_time > depot.service_end + DISTANCE_COMPARISON_TOLERANCE) {
        LOGB(caller << " | TW violation returning to depot: arrival=" << current_time
            << " > depot_end=" << depot.service_end);
    }
}

/// Validates feasibility of all routes in the solution
void validateSolutionFeasibility(const ProblemInstance &problem, const Solution &solution, const char *caller) {
    for (size_t i = 0; i < solution.routes.size(); ++i) {
        validateRouteFeasibility(problem, solution.routes[i], caller);
    }
}

/// Validates that incrementally maintained route variables (earliest_departures, latest_arrivals, demands)
/// match values recomputed from scratch. Catches drift from incorrect incremental updates.
void validateRouteVariables(const ProblemInstance &problem, const Route &route, const char *caller) {
    if (route.customers.empty()) return;

    int n = route.customers.size();

    // Check vector sizes
    if ((int)route.earliest_departures.size() != n) {
        LOGB(caller << " | earliest_departures size " << route.earliest_departures.size()
            << " != customers size " << n);
        return;
    }
    if ((int)route.latest_arrivals.size() != n + 1) {
        LOGB(caller << " | latest_arrivals size " << route.latest_arrivals.size()
            << " != customers size + 1 = " << n + 1);
        return;
    }
    if ((int)route.demands.size() != n) {
        LOGB(caller << " | demands size " << route.demands.size()
            << " != customers size " << n);
        return;
    }

    // Recompute earliest_departures from scratch
    std::vector<TimeType> expected_ed(n);
    expected_ed[0] = std::max(problem.nodes[route.customers[0]].service_start,
                              problem.distance_matrix[problem.start_depot_index][route.customers[0]])
                     + problem.nodes[route.customers[0]].service_length;
    for (int j = 1; j < n; ++j) {
        expected_ed[j] = std::max(expected_ed[j - 1] + problem.distance_matrix[route.customers[j - 1]][route.customers[j]],
                                  problem.nodes[route.customers[j]].service_start)
                         + problem.nodes[route.customers[j]].service_length;
    }

    // Recompute latest_arrivals from scratch
    std::vector<TimeType> expected_la(n + 1);
    expected_la[n] = problem.nodes[problem.end_depot_index].service_end;
    expected_la[n - 1] = std::min(expected_la[n] - problem.distance_matrix[route.customers[n - 1]][problem.end_depot_index]
                                  - problem.nodes[route.customers[n - 1]].service_length,
                                  problem.nodes[route.customers[n - 1]].service_end);
    for (int j = n - 2; j >= 0; --j) {
        expected_la[j] = std::min(expected_la[j + 1] - problem.distance_matrix[route.customers[j]][route.customers[j + 1]]
                                  - problem.nodes[route.customers[j]].service_length,
                                  problem.nodes[route.customers[j]].service_end);
    }

    // Recompute demands from scratch
    std::vector<int> expected_demands(n);
    expected_demands[0] = problem.nodes[route.customers[0]].demand;
    for (int j = 1; j < n; ++j) {
        expected_demands[j] = expected_demands[j - 1] + problem.nodes[route.customers[j]].demand;
    }

    // Compare earliest_departures
    for (int j = 0; j < n; ++j) {
        if (std::abs(route.earliest_departures[j] - expected_ed[j]) > DISTANCE_COMPARISON_TOLERANCE) {
            LOGB(caller << " | earliest_departures[" << j << "] (customer " << route.customers[j]
                << ") mismatch! Stored: " << route.earliest_departures[j]
                << ", Expected: " << expected_ed[j]);
        }
    }

    // Compare latest_arrivals
    for (int j = 0; j <= n; ++j) {
        if (std::abs(route.latest_arrivals[j] - expected_la[j]) > DISTANCE_COMPARISON_TOLERANCE) {
            LOGB(caller << " | latest_arrivals[" << j << "]"
                << (j < n ? " (customer " + std::to_string(route.customers[j]) + ")" : " (depot return)")
                << " mismatch! Stored: " << route.latest_arrivals[j]
                << ", Expected: " << expected_la[j]);
        }
    }

    // Compare demands
    for (int j = 0; j < n; ++j) {
        if (route.demands[j] != expected_demands[j]) {
            LOGB(caller << " | demands[" << j << "] (customer " << route.customers[j]
                << ") mismatch! Stored: " << route.demands[j]
                << ", Expected: " << expected_demands[j]);
        }
    }
}

/// Validates solution-level consistency: routes_count, customer_to_route mapping,
/// pickup-delivery pairing, and that every customer appears exactly once.
void validateSolutionConsistency(const ProblemInstance &problem, const Solution &solution, const char *caller) {
    // 1. routes_count matches actual non-empty routes
    int actual_non_empty = 0;
    for (const auto &route : solution.routes) {
        if (!route.customers.empty()) ++actual_non_empty;
    }
    if (actual_non_empty != solution.routes_count) {
        LOGB(caller << " | routes_count mismatch! Stored: " << solution.routes_count
            << ", Actual non-empty: " << actual_non_empty);
    }

    // 2. Every non-depot customer appears exactly once across all routes + absent_customers
    //    and customer_to_route mapping is consistent
    std::vector<int> customer_count(problem.dimension, 0);

    for (size_t r = 0; r < solution.routes.size(); ++r) {
        for (int customer : solution.routes[r].customers) {
            if (problem.isDepot(customer)) {
                LOGB(caller << " | Depot " << customer << " found in route " << r);
                continue;
            }
            customer_count[customer]++;
            if (customer_count[customer] > 1) {
                LOGB(caller << " | Customer " << customer << " appears multiple times in routes");
            }
            // Check customer_to_route mapping
            if (solution.customer_to_route[customer] != (int)r) {
                LOGB(caller << " | customer_to_route[" << customer << "] = "
                    << solution.customer_to_route[customer] << ", but found in route " << r);
            }
        }
    }

    for (int customer : solution.absent_customers) {
        customer_count[customer]++;
        if (customer_count[customer] > 1) {
            LOGB(caller << " | Customer " << customer << " in absent_customers but also in a route");
        }
        if (solution.customer_to_route[customer] != -1) {
            LOGB(caller << " | customer_to_route[" << customer << "] = "
                << solution.customer_to_route[customer] << ", but customer is absent");
        }
    }

    // Check no customer is missing entirely (except depots)
    for (int i = 0; i < problem.dimension; ++i) {
        if (problem.isDepot(i)) continue;
        if (customer_count[i] == 0) {
            LOGB(caller << " | Customer " << i << " missing from both routes and absent_customers");
        }
    }

    // 3. Pickup-delivery pairs are in the same route
    for (size_t r = 0; r < solution.routes.size(); ++r) {
        for (int customer : solution.routes[r].customers) {
            const Node &node = problem.nodes[customer];
            if (node.isPickup() && node.delivery_sibling != 0) {
                int delivery = node.delivery_sibling;
                if (solution.customer_to_route[delivery] != (int)r) {
                    LOGB(caller << " | Pickup " << customer << " in route " << r
                        << " but delivery " << delivery << " in route "
                        << solution.customer_to_route[delivery]);
                }
            }
        }
    }
}
