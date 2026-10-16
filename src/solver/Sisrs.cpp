#include "solver/Sisrs.hpp"

#include "solver/CustomerSorting.hpp"
#include "util/Logging.hpp"
#include "util/Validators.hpp"

Sisrs::Sisrs(ProblemInstance &p, const std::string &config_path, bool is_verbose) : gen(std::random_device{}()),
                                                                   problem(p),
                                                                   sorting(std::make_unique<CustomerSorting>(gen)),
                                                                   is_verbose(is_verbose) {
    config.load(config_path);
    setupParameters();
}


std::unique_ptr<Solution> Sisrs::createInitialSolution() const {
    auto initial_solution = std::make_unique<Solution>(problem);

    // All customers start as absent — recreate() will insert them
    for (int i = 0; i < problem.dimension; ++i) {
        if (!problem.isDepot(i))
            initial_solution->absent_customers.push_back(i);
    }

    // Create empty routes (depot → depot)
    DistanceType depot_cost = problem.distance_matrix[problem.start_depot_index][problem.end_depot_index];
    for (int i = 0; i < problem.vehicles; ++i) {
        initial_solution->routes.emplace_back();
        Route &route = initial_solution->routes.back();
        route.cost = depot_cost;
        route.latest_arrivals.push_back(0);
        initial_solution->total_cost += depot_cost;
    }

    return initial_solution;
}


void Sisrs::localSearch() {
    TIMER_START(localSearch);

    // Create an initial solution
    TIMER_START(createInitialSolution);
    sol_current = createInitialSolution();
    TIMER_END_MS(createInitialSolution);

    // Other solution objects to store results
    // Currently best known solution
    sol_best = std::make_unique<Solution>(*sol_current);
    // Neighbor - ruin&repair of the current solution
    sol_neighbor = std::make_unique<Solution>(*sol_current);
    // Used by sortByPrecomputed walk path to check absent customers without a temp buffer
    sorting->setCustomerToRoute(sol_neighbor->customer_to_route);
    // BEST_FREQ dynamic sort initialization (only when weight > 0)
    if (use_best_freq) {
        best_freq_counts.assign(problem.dimension, 0.0);
        sorting->setBestFreqData(best_freq_counts);
        // Exclude BEST_FREQ from selection pool during warmup
        auto w = sorting->getWeights();
        best_freq_saved_weight = w[BEST_FREQ];
        w[BEST_FREQ] = 0;
        sorting->setWeights(w);
    }
    sorting->setBestFreqActive(false);

    output.recordImprovement(0, sol_current->routes_count, sol_current->total_cost, sol_best->total_score, "none");

    maximizeScore(n_iter);

    TIMER_END_MS(localSearch);
}

int Sisrs::randomSubstringStart(int full_length, int output_length) {
    int minStartIndex = 0;
    int maxStartIndex = full_length - output_length;

    std::uniform_int_distribution<> dist(minStartIndex, maxStartIndex);
    return dist(gen);
}

int Sisrs::randomSubstringStartIncluding(int full_length, int output_length, int must_include_index) {
    int minStartIndex = std::max(0, must_include_index - output_length + 1);
    int maxStartIndex = std::min(full_length - output_length, must_include_index);

    std::uniform_int_distribution<> dist(minStartIndex, maxStartIndex);
    return dist(gen);
}

std::vector<int> Sisrs::randomSubstringIncluding(const std::vector<int> &input_string, int output_length,
                                                 int must_include_index) {
    int n = input_string.size();

    if (output_length > n || output_length <= 0) {
        throw std::invalid_argument("Invalid output_length: " + std::to_string(output_length) +
                                    " (string length " + std::to_string(n) + ")");
    }

    if (must_include_index < 0 || must_include_index >= n) {
        throw std::invalid_argument("Invalid must_include_index: " + std::to_string(must_include_index) +
                                    " (string length " + std::to_string(n) + ")");
    }

    int start_index = randomSubstringStartIncluding(n, output_length, must_include_index);

    std::vector<int> result(input_string.begin() + start_index, input_string.begin() + start_index + output_length);
    return result;
}

// Ruin method: remove strings of customers from routes near a random seed
void Sisrs::ruin() {
    // Average string cardinality bounded by remaining-customers-per-route ratio
    float cardinality = std::min(static_cast<float>(max_cardinality),
                                 (problem.customer_count - sol_neighbor->absent_customers.size()) / static_cast<float>(
                                     sol_neighbor->routes_count));

    float max_strings = (4.0f * average_removed) / (1.0f + cardinality);
    std::uniform_real_distribution<float> dist(1.0f, max_strings);

    // Added bound on the problem size to make sure the number is sane
    int strings_to_remove = std::min(static_cast<size_t>(std::floor(dist(gen))), sol_neighbor->routes.size());

    // Pick a random active customer by choosing uniformly across all routed customers
    int total_active = 0;
    for (const auto &route : sol_neighbor->routes) {
        total_active += route.customers.size();
    }
    if (total_active == 0) {
        return;
    }
    std::uniform_int_distribution<> dist_customer(0, total_active - 1);
    int flat_index = dist_customer(gen);
    int customer_seed = -1;
    for (const auto &route : sol_neighbor->routes) {
        if (flat_index < static_cast<int>(route.customers.size())) {
            customer_seed = route.customers[flat_index];
            break;
        }
        flat_index -= route.customers.size();
    }

    // Routes that will be ruined
    int ruined_routes_count = 0;

    // Index of the next customer based on the adjacency matrix
    int adj_index = 0;

    // Walk nearest neighbors of the seed customer until enough routes are ruined
    while (ruined_routes_count < strings_to_remove && adj_index < problem.dimension) {
        const int next_customer = problem.adjacency_matrix[customer_seed][adj_index];
        const int next_customers_route_index = sol_neighbor->customer_to_route[next_customer];
        ++adj_index;

        // Skip absent customers and depots
        if (next_customers_route_index == -1) {
            continue;
        }

        Route &route = sol_neighbor->routes[next_customers_route_index];

        // Skip already ruined route
        if (route.ruined) {
            continue;
        }

        // Pick how many customers to remove from this route
        int route_total_length = route.customers.size();
        float remove_max_cardinality = std::min(static_cast<float>(route_total_length), cardinality);
        std::uniform_real_distribution<float> dist(0.0f, remove_max_cardinality);

        int to_remove_cardinality = std::floor(dist(gen)) + 1;

        // Choose string or split-string removal
        const std::vector<int> customer_vector = route.customers;
        int customer_index = 0;
        while (next_customer != customer_vector[customer_index]) {
            ++customer_index;
        }

        std::uniform_real_distribution dist_alpha(0.0f, 1.0f);

        std::vector<int> to_remove_customers;

        if (dist_alpha(gen) > alpha || to_remove_cardinality == 1 || route_total_length == to_remove_cardinality) {
            // 'string'

            to_remove_customers = randomSubstringIncluding(customer_vector, to_remove_cardinality, customer_index);
        } else {
            // 'split string'

            // Find m
            int m = 1;
            std::uniform_real_distribution<float> dist_beta(0.0f, 1.0f);
            while (m < route_total_length - to_remove_cardinality && dist_beta(gen) > beta) {
                ++m;
            }

            // Whole string (l + m) size
            int whole_size = to_remove_cardinality + m;
            std::vector<int> to_remove_whole = randomSubstringIncluding(customer_vector, whole_size, customer_index);

            // Which part (of size m) will be preserved
            int kept_start_index = randomSubstringStart(whole_size, m);

            // Fill the to-be-removed vector, skip m customers in the middle
            int b = 0;
            while (b < whole_size) {
                to_remove_customers.push_back(to_remove_whole[b]);

                ++b;

                if (b == kept_start_index) {
                    b += m;
                }
            }
        }

        // PD - the associated pickup/delivery nodes which were not included by the string are also removed
        std::vector<int> to_remove_siblings;
        for (int customer: to_remove_customers) {
            if (!problem.isDepot(problem.nodes[customer].delivery_sibling)) {
                if (std::find(to_remove_customers.begin(), to_remove_customers.end(),
                              problem.nodes[customer].delivery_sibling) == to_remove_customers.end()) {
                    to_remove_siblings.push_back(problem.nodes[customer].delivery_sibling);
                }
            } else if (!problem.isDepot(problem.nodes[customer].pickup_sibling)) {
                if (std::find(to_remove_customers.begin(), to_remove_customers.end(),
                              problem.nodes[customer].pickup_sibling) == to_remove_customers.end()) {
                    to_remove_siblings.push_back(problem.nodes[customer].pickup_sibling);
                }
            }
        }
        to_remove_customers.insert(to_remove_customers.end(), to_remove_siblings.begin(), to_remove_siblings.end());

        // Remove the customers and mark the route ruined
        sol_neighbor->removeFromRoute(next_customers_route_index, to_remove_customers);
        route.ruined = true;
        ++ruined_routes_count;
    }
}

void Sisrs::maximizeScore(int n_iterations) {
    TIMER_START(maximizeScore);
    TIMER_ACCUM_DECLARE(ruin);
    TIMER_ACCUM_DECLARE(recreate);
    TIMER_ACCUM_DECLARE(acceptance);

    cooling = pow(t_f / t_0, 1.0 / n_iterations);

    std::uniform_real_distribution<float> dis(0.0f, 1.0f);

    double t_current = t_0;

    // Track initial state if progress tracking is enabled
    if (output.track_progress && output.progress_sample_interval > 0) {
        output.recordProgress(0, *sol_current, *sol_best);
    }

    for (int i = 0; i < n_iterations; ++i) {
        if (is_verbose && i % 100000 == 0) {
            std::cout << "Iteration " << i << "/" << n_iterations << "   Best solution value: " << sol_best->total_score << std::endl;
        }
        // Copy current solution to neighbor
        *sol_neighbor = *sol_current;

        // Apply ruin operator
        TIMER_ACCUM_START(ruin);
        ruin();
        TIMER_ACCUM_END(ruin);

        double t_coefficient = log(dis(gen));

        TIMER_ACCUM_START(recreate);
        bool recreate_success = recreate();
        TIMER_ACCUM_END(recreate);

        TIMER_ACCUM_START(acceptance);
        if (recreate_success) {
            LOGD("Iter=" << i
                << " Neighbor|Current:" <<
                " Score=" << sol_neighbor->total_score << "|" << sol_current->total_score <<
                "; Cost=" << sol_neighbor->total_cost << "|" << sol_current->total_cost <<
                "; Vehicles=" << sol_neighbor->routes_count << "|" << sol_current->routes_count);

            // Accept neighbor if its score-minus-omega-weighted-cost beats the current annealed threshold.
            // t_coefficient is log(uniform[0,1)) so it's negative — at high T the threshold drops, allowing worse moves.
            double current_annealed_score = sol_current->total_score - omega * sol_current->total_cost + t_current * t_coefficient;
            if (sol_neighbor->total_score - omega * sol_neighbor->total_cost > current_annealed_score)
            {
                LOGI("Accepting better solution [Iter=" << i
                    << "; T=" << t_current
                    << "; Rand/log=" << t_coefficient
                    << "; Anneal thresh=" << current_annealed_score
                    << "; Sorting=" << last_sorting
                    << "] Neighbor|Current: "
                    << "Score=" << sol_neighbor->total_score << "|" << sol_current->total_score
                    << "; Cost=" << sol_neighbor->total_cost << "|" << sol_current->total_cost);

                sol_neighbor->resetRoutes();
                // Update the solution
                *sol_current = *sol_neighbor;

                // Update best solution
                if (sol_neighbor->total_score > sol_best->total_score)
                {
                    LOGI("New best solution [Iter=" << i
                        << "; Sorting=" << last_sorting
                        << "] Best|Neighbor: "
                        << "Score=" << sol_best->total_score << "|" << sol_neighbor->total_score
                        << "; Cost=" << sol_best->total_cost << "|" << sol_neighbor->total_cost);

                    *sol_best = *sol_neighbor;

                    // BEST_FREQ: update frequency counts after threshold (skip when weight=0)
                    if (use_best_freq && i >= static_cast<int>(n_iterations * best_freq_start_pct)) {
                        for (auto &c : best_freq_counts) c *= best_freq_decay;
                        for (int node = 0; node < problem.dimension; ++node) {
                            if (sol_best->customer_to_route[node] != -1) {
                                best_freq_counts[node] += 1.0;
                            }
                        }
                        if (!sorting->isBestFreqActive()) {
                            // First activation: restore BEST_FREQ weight in selection pool
                            auto w = sorting->getWeights();
                            w[BEST_FREQ] = best_freq_saved_weight;
                            sorting->setWeights(w);
                        }
                        sorting->setBestFreqActive(true);
                    }

                    output.recordImprovement(n_iter - n_iterations + i + 1, sol_best->routes_count,
                                             sol_best->total_cost, sol_best->total_score, last_sorting);
                }
            }
        }
        TIMER_ACCUM_END(acceptance);

        // Track progress at sampling interval
        if (output.track_progress && output.progress_sample_interval > 0 && (i + 1) % output.progress_sample_interval == 0) {
            output.recordProgress(n_iter - n_iterations + i + 1, *sol_current, *sol_best);
        }

        // Validate solution feasibility at end of iteration
        VALIDATE_SOLUTION_FEASIBILITY(problem, *sol_current, __func__);

        // Cool down temperature for next iteration
        t_current *= cooling;
    }

    // Report accumulated timing statistics
    TIMER_ACCUM_REPORT(ruin);
    TIMER_ACCUM_REPORT(recreate);
    TIMER_ACCUM_REPORT(acceptance);
    TIMER_END_MS(maximizeScore);
}


// Recreate method: reinsert absent customers into routes at lowest-cost feasible positions
bool Sisrs::recreate() {
    // --- Sort the absent customers

    // Pick the sorting algorithm
    sorting->sortCustomers(sol_neighbor->absent_customers, problem, last_sorting);
    std::uniform_int_distribution<int> dist_blink(1, 100);

    std::vector<int> new_absent_customers;

    // Shaw-biased selection: build queue from sorted absent customers (reversed: best at end)
    std::vector<int> que;
    que.resize(sol_neighbor->absent_customers.size());
    std::reverse_copy(sol_neighbor->absent_customers.begin(),
                      sol_neighbor->absent_customers.end(), que.begin());

    // Per-iteration randomized Shaw exponent
    std::uniform_real_distribution<float> dist_shaw_y(0.0f, 1.0f);
    double current_shaw = shaw * dist_shaw_y(gen);

    // Iterate over all unserved customers using Shaw-biased selection
    while (!que.empty()) {
        // Shaw-biased index selection: exponent 0 always takes the best (end of queue), a higher exponent spreads the choice over the queue
        int index = static_cast<int>(que.size()) - 1;
        if (last_sorting != "RANDOM" && current_shaw > 0.0001f) {
            std::uniform_real_distribution<float> dist_shaw_r(0.0f, 1.0f);
            index = static_cast<int>(std::floor(que.size() * std::pow(dist_shaw_r(gen), current_shaw)));
            if (index >= static_cast<int>(que.size())) index = static_cast<int>(que.size()) - 1;
        }
        int customer = que[index];
        que.erase(que.begin() + index);
        DistanceType insert_best_cost = COST_MAX;
        // Skip already explored customers
        if (sol_neighbor->customer_to_route[customer] != -1 ||
            std::find(new_absent_customers.begin(), new_absent_customers.end(), customer) != new_absent_customers.
            end()) {
            continue;
        }

        int pickup_customer = customer;
        if (problem.nodes[customer].isDelivery()) {
            if (last_sorting == "CLOSE_PICKUP") {
                continue;
            }

            pickup_customer = problem.nodes[pickup_customer].pickup_sibling;
        } else if (last_sorting == "CLOSE_DELIVERY") {
            continue;
        }

        const Node &pickup_node = problem.nodes[pickup_customer];

        const int delivery_customer = pickup_node.delivery_sibling;
        const Node &delivery_node = problem.nodes[delivery_customer];

        // Route in which the best position was found
        int insert_best_route_index = -1;

        // Positions inside route with lowest cost
        int insert_best_position_pickup;
        int insert_best_position_delivery;

        for (int i = 0; i < sol_neighbor->routes.size(); ++i) {
            const auto &route = sol_neighbor->routes[i];

            // Only viable routes
            if (route.customers.empty()) {
                continue;
            }

            int route_size = route.customers.size();

            // j is the insertion index in the route:
            //   j = 0            means after the depot, before the first customer
            //   j = route_size   means at the end of the route, behind the last customer
            // Customers on indices j - 1 and j are the inserted customer's new neighbors.
            for (int j = 0; j < route_size + 1; ++j) {
                // Check vehicle space feasibility
                if (j < route_size && j > 0 && route.demands[j - 1] + pickup_node.demand > problem.capacity) {
                    continue;
                }

                int next_customer_p = (j < route_size) ? route.customers[j] : problem.end_depot_index;
                int prev_customer_p = (j > 0) ? route.customers[j - 1] : problem.start_depot_index;

                DistanceType distance_to_prev_p = problem.distance_matrix[prev_customer_p][pickup_customer];
                DistanceType distance_to_next_p = problem.distance_matrix[pickup_customer][next_customer_p];

                // Check TW feasibilities
                TimeType previous_service_start = 0;

                if (j != 0) {
                    previous_service_start = route.earliest_departures[j - 1];
                }

                // Feasibility broken, inserting in later positions is also impossible
                if (previous_service_start + distance_to_prev_p > pickup_node.service_end) {
                    break;
                }

                // Ensure that we visit next customer in time
                if (std::max(previous_service_start + distance_to_prev_p, pickup_node.service_start) + pickup_node.
                    service_length + distance_to_next_p > route.latest_arrivals[j]) {
                    continue;
                }

                // We have a feasible pickup position. Now we need to find a delivery position

                // How many positions in the route remain, in which we want to try insert the delivery customer
                int delivery_possible_positions = route_size - j + 1;

                // Earliest possible departures in nodes after the pickup customer might be affected
                // Pickup customer is not technically in the route yet
                // First, the forward time slack has to be calculated with regard to the pickup customer
                DistanceType earliest_departure_new;

                if (j == 0) {
                    earliest_departure_new = std::max(distance_to_prev_p, pickup_node.service_start) + pickup_node.
                                             service_length;
                } else {
                    earliest_departure_new = std::max(route.earliest_departures[j - 1] + distance_to_prev_p,
                                                      pickup_node.service_start) + pickup_node.service_length;
                }

                // Finding a feasible delivery spot
                for (int o = 0; o < delivery_possible_positions; ++o) {
                    int real_route_pos = j + o;

                    // Demand constraint
                    if (o > 0 && route.demands[real_route_pos - 1] + pickup_node.demand > problem.capacity) {
                        break;
                    }

                    // Update the earliest possible departure for the customer preceding the delivery node's potential position
                    // Departure from the previous node is still directly affected by the distance from pickup
                    if (o == 1) {
                        earliest_departure_new = std::max(earliest_departure_new + distance_to_next_p,
                                                          problem.nodes[route.customers[j]].service_start) + problem.
                                                 nodes[route.customers[j]].service_length;
                    }
                    // Delivery later, distances are now exclusively between existing customer's sequence
                    else if (o > 1) {
                        earliest_departure_new = std::max(
                                                     earliest_departure_new + problem.distance_matrix[route.customers[
                                                         real_route_pos - 2]][route.customers[real_route_pos - 1]],
                                                     problem.nodes[route.customers[real_route_pos - 1]].service_start) +
                                                 problem.nodes[route.customers[real_route_pos - 1]].service_length;
                    }
                    int next_customer_d = (real_route_pos < route_size)
                                              ? route.customers[real_route_pos]
                                              : problem.end_depot_index;
                    int prev_customer_d = (o > 0) ? route.customers[real_route_pos - 1] : pickup_customer;

                    DistanceType distance_to_prev_d = problem.distance_matrix[prev_customer_d][delivery_customer];
                    DistanceType distance_to_next_d = problem.distance_matrix[delivery_customer][next_customer_d];

                    // Feasibility broken, inserting in later positions is also impossible
                    if (earliest_departure_new + distance_to_prev_d > delivery_node.service_end) {
                        break;
                    }

                    // Ensure that we visit next customer in time
                    if (std::max(earliest_departure_new + distance_to_prev_d, delivery_node.service_start) +
                        delivery_node.service_length + distance_to_next_d > route.latest_arrivals[real_route_pos]) {
                        continue;
                    }

                    // Calculate the insertion cost increase
                    DistanceType insert_here_cost =
                            distance_to_prev_p - problem.distance_matrix[prev_customer_p][next_customer_p] +
                            distance_to_next_d;
                    if (o == 0) {
                        insert_here_cost += problem.distance_matrix[pickup_customer][delivery_customer];
                    } else {
                        insert_here_cost += distance_to_next_p + distance_to_prev_d - problem.distance_matrix[
                            prev_customer_d][next_customer_d];
                    }

                    // Update the best found spot (random blink moved here: faster for small gamma)
                    if (insert_here_cost < insert_best_cost && (dist_blink(gen) > gamma * 100)) {
                        insert_best_cost = insert_here_cost;
                        insert_best_position_pickup = j;
                        insert_best_position_delivery = real_route_pos;
                        insert_best_route_index = i;
                    }
                }
            }
        }

        // No position was found in existing routes
        if (insert_best_route_index == -1) {
            bool assigned_to_empty = false;
            // Scan for an available empty route
            for (int route_index = 0; route_index < sol_neighbor->routes.size(); ++route_index) {
                Route &route = sol_neighbor->routes[route_index];
                if (route.customers.empty()) {
                    // Calculate insertion cost delta for empty route
                    // Empty routes already carry depot→depot cost, so subtract it
                    DistanceType insertion_cost =
                            problem.distance_matrix[problem.start_depot_index][pickup_customer] +
                            problem.distance_matrix[pickup_customer][delivery_customer] +
                            problem.distance_matrix[delivery_customer][problem.end_depot_index] -
                            problem.distance_matrix[problem.start_depot_index][problem.end_depot_index];

                    sol_neighbor->insertIntoRoute(
                        route_index,
                        pickup_customer, 0, // pickup after depot
                        delivery_customer, 0, // delivery after pickup - delivery is inserted first
                        insertion_cost
                    );

                    LOGD("Assigned pair " << pickup_customer << ", " << delivery_customer <<
                        " to empty route using insertIntoRoute.");
                    assigned_to_empty = true;
                    break;
                }
            }

            if (!assigned_to_empty) {
                new_absent_customers.push_back(pickup_customer);
                new_absent_customers.push_back(delivery_customer);
            }
        }

        // A feasible position was found: insert the pickup/delivery pair
        else {
            auto &target_route = sol_neighbor->routes[insert_best_route_index];
            if (
                std::find(target_route.customers.begin(), target_route.customers.end(), pickup_customer) == target_route
                .customers.end() &&
                std::find(target_route.customers.begin(), target_route.customers.end(), delivery_customer) ==
                target_route.customers.end()
            ) {
                sol_neighbor->insertIntoRoute(
                    insert_best_route_index,
                    pickup_customer, insert_best_position_pickup,
                    delivery_customer, insert_best_position_delivery,
                    insert_best_cost
                );
            } else {
                // Should not happen: an absent customer is already in the target route
                LOGB("Insert skipped: pickup or delivery already present in route " << insert_best_route_index);
            }
        }
    }
    sol_neighbor->absent_customers = new_absent_customers;
    return true;
}


void Sisrs::setupParameters() {
    if (!config.loaded) return;

    int iterations = config.get("iterations", 50000);
    bool scaled_iters = config.get("iterations_scaled", true);
    if (scaled_iters) {
        iterations *= problem.customer_count;
    }

    n_iter = iterations;
    t_0 = config.get("initial_temperature", t_0);
    t_f = config.get("final_temperature", t_f);
    if (config.contains("weights")) {
        auto &w_json = config.config["weights"];
        if (w_json.is_object()) {
            sorting->setWeights(CustomerSorting::weightsFromNames(w_json));
        } else {
            sorting->setWeights(w_json.get<std::vector<int>>());
        }
    }
    max_cardinality = config.get("max_cardinality", max_cardinality);
    average_removed = config.get("average_removed", average_removed);
    alpha = config.get("split_procedure_choice_probability", alpha);
    beta = config.get("split_string_removal_parameter", beta);
    gamma = config.get("recreate_blink_rate", gamma);

    shaw = config.get("shaw", shaw);
    omega = config.get("omega", omega);

    // BEST_FREQ parameters
    best_freq_decay = config.get("best_freq_decay", best_freq_decay);
    best_freq_start_pct = config.get("best_freq_start_pct", best_freq_start_pct);
    auto w = sorting->getWeights();
    use_best_freq = (BEST_FREQ < static_cast<int>(w.size()) && w[BEST_FREQ] > 0);

    // Progress tracking parameters
    output.track_progress = config.get("track_progress", output.track_progress);
    output.progress_sample_interval = config.get("progress_sample_interval", output.progress_sample_interval);

    // Precompute global ranks for all static sort criteria
    sorting->precomputeRanks(problem);
}

bool Sisrs::saveJson(const std::string &path, float duration) {
    return output.saveJson(path, duration, *sol_best, problem, logParameters());
}

nlohmann::json Sisrs::logParameters() {
    nlohmann::json algorithm_stats;
    // SA
    algorithm_stats["StartingTemperature"] = t_0;
    algorithm_stats["FinalTemperature"] = t_f;
    algorithm_stats["TotalIterations"] = n_iter;

    // SISRs
    algorithm_stats["MaxCardinality"] = max_cardinality;
    algorithm_stats["AverageRemoved"] = average_removed;
    algorithm_stats["Alpha"] = alpha;
    algorithm_stats["Beta"] = beta;
    algorithm_stats["Gamma"] = gamma;

    algorithm_stats["Omega"] = omega;
    algorithm_stats["Shaw"] = shaw;
    algorithm_stats["BestFreqDecay"] = best_freq_decay;
    algorithm_stats["BestFreqStartPct"] = best_freq_start_pct;

    algorithm_stats["Sortings"] = nlohmann::json::array();

    // Recreate orderings
    auto w = sorting->getWeights();
    for (int i = 0; i < SORT_ALGO_COUNT; ++i) {
        int weight = (i < static_cast<int>(w.size())) ? w[i] : 0;
        algorithm_stats["Sortings"].push_back({CustomerSorting::SortAlgorithmNames[i], weight});
    }

    return algorithm_stats;
}
