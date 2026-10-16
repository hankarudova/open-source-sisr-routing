# Open-source C++ implementation of Slack Induction by String Removals for capacitated team orienteering pickup and delivery problem with time windows

### Authors: Jan Ševeček, Václav Sobotka, Hana Rudová, Faculty of Informatics, Masaryk University, Brno, Czech Republic

The capacitated team orienteering pickup and delivery problem with time windows (CTOPDPTW) combines the pickup and delivery problem with time windows (PDPTW) with the team orienteering problem: a fixed fleet serves a subset of the requests so that the total score of the served requests is maximized.


## Getting started

### Prerequisites

You'll need the following tools installed on your system:

* **C++ Compiler** (supporting C++20 or newer; tested with GCC and MSVC 2022)
* **CMake** (version 3.10 or newer)

### Building the project

Linux (GCC):

```bash
cd <project-dir>
cmake -S . -B build
cmake --build build
```

Windows (MSVC):

```bash
cd <project-dir>
cmake -S . -B build
cmake --build build --config Release
```

The main executable called __solver__ will be located in `build/` (`build/Release/` with MSVC).

---

### Running the solver

The minimum required set of solver arguments includes the paths to the instance and configuration files:

```bash
cd <project-dir>
./build/solver --instance <path-to-input> --configuration <path-to-config>
```

For example, the following command solves one of the benchmark instances with the default configuration and prints the search progress:

```bash
cd <project-dir>
./build/solver --instance benchmark_instances/tuning/LC1_2_1_c.json --configuration config.json --verbose
```

Additionally, the following optional named arguments are available:

* --output-json <path-to-json-output-file>      Path to the output file to save the JSON-style result.
* --output-agg <path-to-agg-output-file>        Path to the output file to save (append) the aggregated run result (instance name, total score, total cost, number of routes, runtime).
* -v, --verbose                                 False by default. Enables a verbose mode, printing the search progress every 100,000 iterations.
* -h, --help                                    Prints the manual for the CLI arguments.

The last line printed to the standard output is `Best solution score (sum of all request scores), distance & no. vehicles: <score> (<sum>) <distance> <vehicles> Computation time (s): <runtime>`.

### Configuration

The default configuration is in `config.json`. All keys are optional; a missing key takes the value it has in `config.json`.

| Key | Meaning |
|---|---|
| `iterations` | Number of iterations. With `iterations_scaled: true` the value is multiplied by the number of customers. |
| `initial_temperature`, `final_temperature` | Simulated annealing temperatures. |
| `weights` | Selection weights of the customer sorting strategies used by the recreate step (object keyed by strategy name; strategies that are not listed get weight 0). |
| `best_freq_decay`, `best_freq_start_pct` | Setup of the `BEST_FREQ` sorting (frequency of customers in best solutions; decay factor and the share of iterations after which counting starts). |
| `max_cardinality`, `average_removed`, `split_procedure_choice_probability`, `split_string_removal_parameter` | String removal (ruin) parameters. |
| `recreate_blink_rate` | Blink rate of the greedy insertion. |
| `shaw` | Randomization of the insertion order in the recreate step (0 = customers are inserted strictly in the order given by the sorting). |
| `omega` | Weight of the route cost in the acceptance criterion (`score - omega * cost`). |
| `track_progress`, `progress_sample_interval` | Store the search progress into the JSON output every N iterations. |

## Data

### Instances

The instances build on the standard PDPTW benchmark of Li and Lim [1]. We obtained the original instances from the SINTEF page [2]. The locations, demands, time windows, service times and the pickup–delivery pairing are taken from the original instances; a score is added to every request and the fleet is reduced to a quarter of the best-known number of vehicles, so that only a part of the requests can be served. Two instances are derived from every original one, differing in the scores: `<name>_n.json` (scores drawn from a normal distribution) and `<name>_c.json` (scores based on the characteristics of the request).

The instances used in our experiments are available within the __benchmark_instances__ folder:

* `tuning` — 108 instances (54 original instances with 200, 400 and 600 customers) used for the parameter tuning.
* `experiment` — 180 instances (90 original instances with 200 to 1000 customers, disjoint from the tuning set) used for the final experiments.

### Instance format

The solver reads JSON instances. The format is shared by our solvers for the whole problem family, so it contains fields that this solver does not use.

```
{
  "Name": "lc1_2_1_n",
  "Meta": { ... },                       how the instance was generated (source file, seed, ...)
  "Coordinates": [[x, y], ...],          one entry per location
  "DistanceMatrix": [[...], ...],        optional, see below
  "TimeMatrix": [[...], ...],            optional
  "Requests": [{
      "Id": 0,
      "Pickup": 3, "Delivery": 75,       location indices
      "Score": 23,
      "PickupTimeWindow": {"Min": 65, "Max": 146},
      "PickupServiceExpectation": 90,
      "DeliveryTimeWindow": {"Min": 997, "Max": 1068},
      "DeliveryServiceExpectation": 90,
      "PalletSpaceExpectation": 10,       demand, loaded at the pickup and unloaded at the delivery
      ...
  }],
  "Vehicles": [{"Id": 0, "CapacityVolume": 200, "MaxDuration": 1236, ...}]
}
```

* Locations are indexed from 0. Location 0 is the depot, which is both the start and the end of every route.
* The score of a request is collected when both its pickup and its delivery are served.
* The fleet is homogeneous. Its size is the number of entries in `Vehicles`; the capacity and the maximal route duration are taken from the first one.
* Distances are two-dimensional Euclidean distances between the coordinates, computed in double precision and not rounded. Travel times are equal to the distances.
* `DistanceMatrix` is optional. When it is present, the solver uses it; otherwise, it computes the distances from `Coordinates`. The instances in the __benchmark_instances__ folder do not contain the matrices, which keeps them small; both ways give identical distances.
* This solver reads `Requests` (`Id`, `Pickup`, `Delivery`, `Score`, time windows, service expectations, `PalletSpaceExpectation`), `Vehicles` (`CapacityVolume`, `MaxDuration`), `Coordinates` and `DistanceMatrix`. The remaining fields, including `TimeMatrix`, are not used.

### Generator

The __generator__ folder contains the scripts which create the instances from the original PDPTW instances [1], together with their own README, a sample input file and tests. The original Li & Lim instances, which are the input of the generator, can be obtained from the SINTEF page [2].

### Solutions

The JSON solution files include the resulting routes (including their start/end depot stops), summary data (`SolutionStats`) and the parameter setup used in the given run (`AlgorithmStats`). Location indices match the instance file. Only the used vehicles are listed; the requests whose locations do not appear in any route are unserved.


## Literature

[1] LI, Haibing; LIM, Andrew. A Metaheuristic for the Pickup and Delivery Problem with Time Windows.
In: Proceedings of the 13th IEEE International Conference on Tools with Artificial Intelligence - ICTAI 2001. IEEE, 2001, pp. 160–167.
[2] SINTEF. Li & Lim benchmark. Online. Available from: https://www.sintef.no/projectweb/top/pdptw/li-lim-benchmark/.
