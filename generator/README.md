# Instance generator

Generates instances of the capacitated team orienteering pickup and delivery problem with time windows from the instances of the standard PDPTW benchmark of Li and Lim [1] (`pdp_100` – `pdptw1000`, available at https://www.sintef.no/projectweb/top/pdptw/li-lim-benchmark/; the file in the `sample` folder is one of them). The locations, demands, time windows, service times and the pickup–delivery pairing are taken from the original instance. The generator adds a score to every request and reduces the fleet so that not all requests can be served.

## Prerequisites

* **Python 3.9+** (the commands below use `python3`; on Windows, use `python` or `py` instead)
* **numpy**

## Running the generator

```bash
cd <project-dir>
python3 generator/sintef2std.py <input-file-or-folder> <output-file-or-folder>
```

For example, using the sample instance included in the `sample` folder:

```bash
python3 generator/sintef2std.py generator/sample/lc1_2_1.txt instances
```

creates `instances/lc1_2_1_n.json` and `instances/lc1_2_1_c.json`. With a folder on the input, all `.txt` files in it are converted (recursively, keeping the folder structure). An output path ending with `.json` is taken as a file name, anything else as a folder.

The following optional arguments are available:

* --score-strategy {normal,characteristics}     Create only one of the two scoring variants (both by default).
* --vehicle-ratio <ratio>                       Fleet size as a ratio of the best-known number of vehicles of the original PDPTW instance. Default 0.25.
* --seed <auto|auto:TAG|random|integer>         Seed of the score generation, see below. Default `auto`.
* --with-matrices                               Also writes `DistanceMatrix` and `TimeMatrix` into the instances. By default only the coordinates are written and the solver computes the distances (two-dimensional Euclidean, double precision, not rounded; travel time equals distance). The matrices make the files about 200 times larger.
* -v, --verbose                                 Prints per-file details.
* -h, --help                                    Prints the manual for the CLI arguments.

The conversion has two steps which can also be run separately with an identical result: `sintef2json.py` transcribes the original text file into an intermediate JSON and `json2std.py` creates the instance from it.

## Scoring strategies

The scores are integers from 1 to 35. Two instances are created from every input file:

* `<name>_n.json` — **normal**: every score is drawn independently from a normal distribution with the mean 18 and the standard deviation 5.67, clipped to the range.
* `<name>_c.json` — **characteristics**: the score grows with three characteristics of the request — the length of the trip depot → pickup → delivery → depot, the demand, and the tightness of the time windows (inverse of the average width of the pickup and delivery windows). Each characteristic is normalized to [0, 1] over the requests of the instance, the three values are combined using weights drawn at random for the instance (normalized to sum to 1), and the result is scaled linearly to the score range. The weights are stored in the `Meta` section of the instance.

## Fleet size

The number of vehicles is `round(ratio × best-known number of vehicles)`, at least 1. The best-known numbers of vehicles of the original PDPTW instances are listed in `pdptw_best_known.json` (taken from the results published at https://www.sintef.no/projectweb/top/pdptw/li-lim-benchmark/); for an instance which is not listed, the number of vehicles given in its file is used. The vehicle capacity is taken from the original instance and the maximal route duration is the end of the depot time window. The ratio does not influence the scores.

## Reproducibility

With `--seed auto` the seed is derived from the instance name, so the same input always gives the same output. `--seed auto:TAG` adds the tag to the name and gives a different reproducible dataset for the same input. The output is byte-identical on Linux and Windows. The `Meta` section of every instance stores the source file, scoring strategy, seed, vehicle ratio and the numbers of vehicles.

The instances in the __benchmark_instances__ folder were created with the default vehicle ratio, `--seed auto:tuning` (folder `tuning`) and `--seed auto:experiment` (folder `experiment`).

## Input validation

The input files are checked before the conversion: the first task has to be the depot (zero demand), tasks are numbered consecutively from 0, every pickup refers to a delivery which refers back to it, and their demands cancel out. A file which does not pass is reported with its name and the reason, and nothing is written for it.

## Tests

```bash
python3 -m unittest discover generator/tests
```

## License

The generator is distributed under the same license as the solver, see `LICENSE.txt` in the root folder.

## Literature

[1] LI, Haibing; LIM, Andrew. A Metaheuristic for the Pickup and Delivery Problem with Time Windows.
In: Proceedings of the 13th IEEE International Conference on Tools with Artificial Intelligence - ICTAI 2001. IEEE, 2001, pp. 160–167.
