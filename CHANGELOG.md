# Changelog

This solver is a derivative work of the open-source SISRs solver for the pickup and delivery problem with time windows by Martin Pajerský, Václav Sobotka and Hana Rudová, published on the `pdptw` branch of this repository (commit `2d28f88785b0eb745827fbf327b0fdba753b67c3`; the development started from an internal version of that solver from May 2025). The derived solver was developed within the master's thesis of Jan Ševeček at the Faculty of Informatics, Masaryk University.

The command line interface (`--instance`, `--configuration`, `--output-json`, `--output-agg`, `-v`, `-h`) is the same as in the original. Everything else that differs is listed below.

## Problem

* The problem is the capacitated team orienteering pickup and delivery problem with time windows: the fleet size is given by the instance, every request carries a score, requests may stay unserved, and the solver maximizes the total score of the served requests. The original solved the PDPTW with the hierarchical objective (number of vehicles, then distance) and an unbounded fleet.
* The search is a single phase of simulated annealing over the score. The fleet minimization phase of the original, including its absence counters and the separate parameter sets of the two phases (`fleet_minimise_ratio`, `*_fleet`, `*_distance`), was removed.
* The acceptance criterion compares `score - omega * cost` of the neighbor with the same value of the current solution plus the annealing term. `omega` is a new parameter and the only way the route cost enters the search; the best solution is the one with the highest score.
* The constraints checked at insertion are those of the original: vehicle capacity along the route, time windows of the pickup and the delivery, pickup before delivery in the same route, return to the depot before the end of its time window (the maximal route duration of the vehicles). Requests that fit nowhere are placed into an empty route if one is available, otherwise they stay unserved.
* The original stopped the recreate step as soon as the partial solution could no longer be accepted. This bound does not carry over to the score objective (inserting further requests can still improve the solution) and was removed.

## Input

* Instances are read from the JSON format shared by our solvers for the problem family instead of the Li & Lim text files; the README describes the format. `Requests`, `Vehicles` and `DistanceMatrix` or `Coordinates` are required; a missing one is reported by name.
* The distance matrix is optional. When it is missing, the distances are computed from the coordinates (two-dimensional Euclidean, double precision, not rounded), which gives the same values as the matrices written by the generator and keeps the instance files about 200 times smaller.
* The fleet size, the vehicle capacity and the maximal route duration are taken from `Vehicles`, the request scores from `Score`. Time windows and service times are read as integers.
* A missing or unreadable instance or configuration file, an unknown command line option and a failure to write an output file are errors (exit code 1). The original ran with the default parameters when the configuration file could not be opened.

## Configuration

* The weights of the customer orderings are given by name (the `weights` object); orderings that are not mentioned get weight 0, unknown names are reported and skipped. A positional array is still accepted; its entries refer to the orderings in the order `RANDOM`, `DEMAND`, `FAR`, `CLOSE_PICKUP`, `CLOSE_DELIVERY`, `TW_WIDTH`, `TW_START`, `TW_END`, `PD_DIST`, `SCORE`, `CLOSE_START`, `CLOSE_END`, `KNN_2`, `KNN_5`, `SCORE_DEMAND`, `BEST_FREQ`.
* Removed with the fleet phase: `fleet_minimise_ratio`, `max_cardinality_fleet`, `average_removed_fleet`, `recreate_blink_rate_fleet`, `max_cardinality_distance`, `average_removed_distance`, `recreate_blink_rate_distance`.
* Added: `omega`, `shaw`, `best_freq_decay`, `best_freq_start_pct`, `track_progress`, `progress_sample_interval`.
* Kept: `iterations`, `iterations_scaled`, `initial_temperature`, `final_temperature`, `weights`, `max_cardinality`, `average_removed`, `split_procedure_choice_probability`, `split_string_removal_parameter`, `recreate_blink_rate`.
* The default values in the code are those of `config.json`, i.e. the tuned setting.

## Search

* The recreate step chooses among 16 customer orderings instead of 10. Kept: `RANDOM`, `DEMAND`, `FAR`, `CLOSE_PICKUP`, `CLOSE_DELIVERY`, `TW_WIDTH`, `TW_START`, `TW_END`, `PD_DIST`. `CLOSE` was replaced by `CLOSE_START` and `CLOSE_END` (distance from the start and from the end depot; identical in instances with a single depot). New: `SCORE` (score of the request), `SCORE_DEMAND` (score per unit of demand), `KNN_2` and `KNN_5` (score divided by the summed distance to the 2 or 5 nearest locations) and `BEST_FREQ`.
* `BEST_FREQ` is a dynamic ordering: customers are sorted by how often they were part of the best solutions found so far. The counts are decayed by `best_freq_decay` and incremented at every new best solution; counting starts after the share `best_freq_start_pct` of the iterations and the ordering is not selected before that.
* The ranks of the 14 static orderings are computed once per instance. The absent customers are then ordered either by a walk over the precomputed order or by a sort by rank, whichever is cheaper for their current number. The original sorted with comparators in every recreate step.
* The insertion order can be randomized (`shaw`): the next customer is drawn from the ordered list with a bias towards its head, with the strength of the bias drawn for every recreate step from the interval given by `shaw`; with 0 the order is followed strictly.
* The ruin step (string removal and split string removal) and the insertion evaluation (cheapest feasible positions of the pickup and the delivery, blink rate) are those of the original. The scores of the removed and inserted requests are maintained alongside the costs. Small robustness fixes: the walk over the neighbor list is bounded, a route is looked up only after the customer is known to be routed, and a solution without routed customers is handled.

## Output

* The solution JSON keeps the format of the original and adds the score of every route, the total score and the sum of all request scores (`TotalScore`, `SumAllRequestsScore` in `SolutionStats`), and the parameters of the run including the weights of all 16 orderings. Unused vehicles are not listed and `NumberOfVehicles` counts the used ones. With `track_progress`, the current and the best score, cost and number of vehicles are stored every `progress_sample_interval` iterations (`IterationProgress`).
* The record of improvements includes the score of each new best solution.
* The last line printed to the standard output reports the score of the best solution and the sum of all request scores in addition to the distance and the number of vehicles. The runtime is reported in fractional seconds (whole seconds in the original). The aggregated output line contains the instance name, the total score, the total cost, the number of routes and the runtime.
* The verbose mode prints the best score every 100 000 iterations.
* Fixed from the original: the names in `Sortings` of `AlgorithmStats` were shifted against the weights they belong to; they are now generated from the enumeration of the orderings.

## Code

* The sources were restructured from 7 files in a flat `src/` (about 1750 lines) into 20 files (about 2800 lines) in `io/` (instance reader, configuration reader, output writer), `model/` (instance, route, solution), `solver/` (search, customer sorting) and `util/` (logging, validation). The customer orderings, the output writing and the instance reading are separate units.
* Logging macros with four levels (`LOGD`, `LOGI`, `LOGE`, and `LOGB` for internal inconsistencies) controlled by compile switches; `LOG_BUG` is on by default.
* Optional validation (`VALIDATION_ENABLED`): 8 validators with 23 checks of the route and solution invariants (costs, scores, cumulative loads and times, feasibility, consistency of the customer-to-route mapping), run after every modification of a solution and at the end of every iteration.
* Optional timing (`LOG_TIMING`) of the search phases and of the ruin, recreate and acceptance steps.
* CMake builds with GCC and with MSVC (which keeps its own flags; build with `--config Release`); the sources are collected recursively and `src/` is an include directory. The third-party libraries (cxxopts, nlohmann/json) are unchanged.

## Generator and benchmarks

* `generator/` (6 Python modules and the tests, about 860 lines) creates the instances from the Li & Lim files: `sintef2json.py` transcribes a text file into an intermediate JSON, `json2std.py` adds the scores and reduces the fleet, `sintef2std.py` chains both. Options: scoring strategy (normal distribution or request characteristics), fleet size as a ratio of the best-known number of vehicles (table `pdptw_best_known.json`), seed (derived from the instance name by default, so the output is reproducible and byte-identical on Linux and Windows), optional distance matrices.
* The input files are validated (depot first, consecutive numbering, consistent pickup–delivery pairs and demands) and the `Meta` section of every instance records how it was generated.
* 18 unit tests with golden files, one original Li & Lim file as a sample, and a README of its own.
* `benchmark_instances/` contains the 108 tuning instances (200 to 600 customers) and the 180 experiment instances (200 to 1000 customers) used in the thesis, generated without the distance matrices.
