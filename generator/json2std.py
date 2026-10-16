"""
Convert JSON intermediate format to standardized SISRs input format

Usage: python json2std.py <input_folder_or_file> <output_folder_or_file> [options]

By default, creates BOTH scoring variants (_n and _c suffixes).
Run with -h for the scoring strategies and seed modes.

Examples:
  python json2std.py input.json output.json
    -> Creates BOTH: output_n.json and output_c.json (deterministic, auto seed)

  python json2std.py input.json output.json --score-strategy normal
    -> Creates only: output_n.json

  python json2std.py data/json data/std --vehicle-ratio 0.5
    -> Creates both strategies with half the vehicles (same scores as ratio 1.0)

  python json2std.py data/json data/std --seed 12345
    -> Explicit seed; reproducible regardless of instance name
"""

import argparse
import hashlib
import json
import logging
import os
import sys
from functools import partial
from pathlib import Path

# allow running as a script from any working directory
_ROOT = str(Path(__file__).resolve().parent.parent)
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

import numpy as np
from generator.batch import process_path
from generator.best_known import load_best_known_solutions
from generator.models import Instance, Request, Vehicle, TimeWindow

logger = logging.getLogger(__name__)

BEST_KNOWN_SOLUTIONS = load_best_known_solutions()

STRATEGY_SUFFIXES = {'normal': '_n', 'characteristics': '_c'}
DEFAULT_VEHICLE_RATIO = 0.25  # thesis setting: 25% of best-known fleet
MIN_SCORE = 1
MAX_SCORE = 35
UNLIMITED = 9999999999  # vehicle limits the instances do not use

# argparse epilog shared by json2std and sintef2std
OPTIONS_HELP = """\
Scoring strategies (--score-strategy):
  normal           - Assign scores using normal distribution
                     Output files will have '_n' suffix (e.g., lc1_2_1_n.json)
  characteristics  - Calculate scores based on distance, demand, and time window tightness
                     Uses randomly generated weights for each component
                     Output files will have '_c' suffix (e.g., lc1_2_1_c.json)

Seed modes (--seed):
  auto             - Deterministic seed derived from instance name via MD5 hash (default).
                     Same instance name always produces identical scores and weights.
  auto:<tag>       - Like auto, but salts the hash with <tag> (e.g. auto:test_v1).
                     Produces a different reproducible dataset from the same instances.
  random           - No seed; output differs every run.
  <integer>        - Explicit seed value; reproducible across any instance name.
"""


def _minmax_normalize(arr):
    """Normalize array to [0, 1]; all-equal arrays map to zeros."""
    span = arr.max() - arr.min()
    if span < 1e-6:
        return np.zeros_like(arr)
    return (arr - arr.min()) / span


def normal_score(min_score, max_score):
    """Draw a score from a normal distribution clipped to [min_score, max_score]."""
    mean = (min_score + max_score) / 2
    std = (max_score - min_score) / 6
    val = np.random.normal(loc=mean, scale=std)
    return int(round(np.clip(val, min_score, max_score)))


def calculate_request_characteristics(pickup_task, delivery_task, depot_task, distance_matrix):
    """Return distance, demand and time-window tightness for one request."""
    depot_idx = depot_task['task_no']
    pickup_idx = pickup_task['task_no']
    delivery_idx = delivery_task['task_no']

    total_distance = (distance_matrix[depot_idx][pickup_idx]
                      + distance_matrix[pickup_idx][delivery_idx]
                      + distance_matrix[delivery_idx][depot_idx])

    pickup_tw_width = pickup_task['latest'] - pickup_task['earliest']
    delivery_tw_width = delivery_task['latest'] - delivery_task['earliest']
    avg_tw_width = (pickup_tw_width + delivery_tw_width) / 2

    return {
        'distance': total_distance,
        'demand': abs(pickup_task['demand']),
        'time_window_tightness': 1.0 / (avg_tw_width + 1e-6),
    }


def characteristics_based_scores(pickups, task_by_no, distance_matrix, min_score, max_score, weights):
    """
    Score all requests by weighted, normalized characteristics.

    Higher scores go to requests further from the depot, with higher demand,
    and with tighter time windows.
    """
    characteristics = [
        calculate_request_characteristics(p, task_by_no[p['delivery']], task_by_no[0], distance_matrix)
        for p in pickups
    ]
    if not characteristics:
        return []

    composite = (
        weights['distance'] * _minmax_normalize(np.array([c['distance'] for c in characteristics]))
        + weights['demand'] * _minmax_normalize(np.array([c['demand'] for c in characteristics]))
        + weights['time_window'] * _minmax_normalize(np.array([c['time_window_tightness'] for c in characteristics]))
    )

    if composite.max() - composite.min() < 1e-6:
        return [int(round((min_score + max_score) / 2))] * len(pickups)
    normalized = _minmax_normalize(composite)
    return [int(round(min_score + ns * (max_score - min_score))) for ns in normalized]


def _resolve_seed(base_instance_name, seed_spec):
    """
    Resolve a seed spec ('auto', 'auto:<tag>', 'random', or int string) to an
    integer seed, or None for unseeded.

    Returns:
        (actual_seed, seed_mode)
    """
    if seed_spec == 'auto' or seed_spec.startswith('auto:'):
        tag = seed_spec[5:] if ':' in seed_spec else ''
        key = f"{base_instance_name}_{tag}" if tag else base_instance_name
        hash_val = int(hashlib.md5(key.encode()).hexdigest()[:8], 16)
        return hash_val % (2**31), seed_spec
    if seed_spec == 'random':
        return None, 'random'
    return int(seed_spec), 'explicit'


def _resolve_vehicle_count(base_instance_name, file_value):
    """
    Look up the best-known vehicle count for an instance.

    Returns:
        (n_vehicles, best_known_vehicles) — best_known_vehicles is None when
        the instance has no usable entry and the file value is kept.
    """
    best_known = BEST_KNOWN_SOLUTIONS.get(base_instance_name)
    if isinstance(best_known, dict) and 'vehicles' in best_known:
        n = best_known['vehicles']
        logger.info(f"Using best known vehicle count for {base_instance_name}: {n} vehicles")
        return n, n
    if best_known is not None:
        logger.info(f"Instance {base_instance_name} found in lookup but using default vehicle count: {file_value}")
    else:
        logger.info(f"Instance {base_instance_name} not found in best known solutions, using file value: {file_value}")
    return file_value, None


def _generate_scores(strategy, pickups, task_by_no, distance_matrix):
    """
    Generate request scores for the given strategy.

    Returns:
        (scores, extra_meta) — extra_meta holds strategy-specific metadata
        for the output file (e.g. the drawn characteristics weights).
    """
    if strategy == 'characteristics':
        random_vals = np.random.uniform(0, 1, 3)
        weights = dict(zip(('distance', 'demand', 'time_window'), random_vals / random_vals.sum()))
        logger.info(f"Using characteristics-based scoring with weights: "
                    f"distance={weights['distance']:.3f}, "
                    f"demand={weights['demand']:.3f}, "
                    f"time_window={weights['time_window']:.3f}")
        scores = characteristics_based_scores(pickups, task_by_no, distance_matrix,
                                              MIN_SCORE, MAX_SCORE, weights)
        return scores, {'characteristics_weights': {k: round(v, 3) for k, v in weights.items()}}

    logger.info("Using normal distribution scoring")
    return [normal_score(MIN_SCORE, MAX_SCORE) for _ in pickups], {}


def _build_requests(pickups, task_by_no, scores):
    requests = []
    for idx, pt in enumerate(pickups):
        dt = task_by_no[pt['delivery']]
        requests.append(Request(
            Id=idx,
            Pickup=pt['task_no'],
            Delivery=pt['delivery'],
            Score=scores[idx],
            PickupTimeWindow=TimeWindow(Min=pt['earliest'], Max=pt['latest']),
            PickupServiceExpectation=pt['service'],
            PickupServiceVariance=0,
            DeliveryTimeWindow=TimeWindow(Min=dt['earliest'], Max=dt['latest']),
            DeliveryServiceExpectation=dt['service'],
            DeliveryServiceVariance=0,
            PalletSpaceExpectation=pt['demand'],
            PalletSpaceVariance=0,
        ))
    return requests


def _build_vehicles(count, capacity, depot_latest):
    return [
        Vehicle(
            Id=v,
            StartLocation=0,
            EndLocation=0,
            CapacityVolume=capacity,
            MaxDuration=depot_latest,  # routes have to return before the depot closes
            MaxDurationSoft=UNLIMITED,
            EarliestStart=0,
            LatestStart=UNLIMITED,
        )
        for v in range(count)
    ]


def build_standardized(input_file, strategy, vehicle_ratio, seed_spec, with_matrices=False):
    """Convert one intermediate JSON file to the standardized format."""
    with open(input_file, encoding='utf-8') as f:
        data = json.load(f)
    tasks = data['tasks']
    vehicle_cap = data['meta']['capacity']
    coordinates = [[t['x'], t['y']] for t in tasks]

    # Lowercase for case-insensitive BKS lookup (SINTEF files use LC1_2_1)
    base_instance_name = os.path.splitext(os.path.basename(input_file))[0].lower()

    actual_seed, seed_mode = _resolve_seed(base_instance_name, seed_spec)
    if actual_seed is not None:
        # the legacy global generator is kept on purpose: it reproduces the published instances
        np.random.seed(actual_seed)
        logger.info(f"Seed ({seed_mode}): {actual_seed}")
    else:
        logger.info("Seed: random (not reproducible)")

    original_vehicles = data['meta']['vehicles']
    n_vehicles, best_known_vehicles = _resolve_vehicle_count(base_instance_name, original_vehicles)

    task_by_no = {t['task_no']: t for t in tasks}
    pickups = [t for t in tasks if t['task_no'] != 0 and t['demand'] > 0]
    points = np.array(coordinates, dtype=float)
    distance_matrix = np.sqrt(((points[:, None, :] - points[None, :, :]) ** 2).sum(axis=-1))

    output_meta = {
        'source_file': os.path.basename(input_file),
        'scoring_strategy': strategy,
        'seed': actual_seed,
        'original_vehicles': original_vehicles,
        'vehicle_ratio': vehicle_ratio,
    }
    if best_known_vehicles is not None:
        output_meta['best_known_vehicles'] = best_known_vehicles

    scores, extra_meta = _generate_scores(strategy, pickups, task_by_no, distance_matrix)
    output_meta.update(extra_meta)

    final_vehicle_count = max(1, round(n_vehicles * vehicle_ratio))
    output_meta['final_vehicles'] = final_vehicle_count
    if vehicle_ratio != 1.0:
        logger.info(f"Applied vehicle ratio {vehicle_ratio}: {n_vehicles} -> {final_vehicle_count} vehicles")

    instance = Instance(
        Requests=_build_requests(pickups, task_by_no, scores),
        Vehicles=_build_vehicles(final_vehicle_count, vehicle_cap,
                                 task_by_no[0]['latest']),
        Coordinates=coordinates,
        # travel time equals distance
        DistanceMatrix=distance_matrix.tolist() if with_matrices else None,
        TimeMatrix=distance_matrix.tolist() if with_matrices else None,
        Name=base_instance_name + STRATEGY_SUFFIXES[strategy],
        Meta=output_meta,
    )
    return instance.to_json()


def convert(input_path, output_path, strategies=None,
            vehicle_ratio=DEFAULT_VEHICLE_RATIO, seed='auto', with_matrices=False):
    """
    Convert a file or folder of intermediate JSON instances.

    Args:
        input_path: Input JSON file or folder.
        output_path: Output file or folder.
        strategies: Scoring strategies to run; None runs all.
        vehicle_ratio: Fleet size ratio applied to the best-known vehicle count.
        seed: Seed spec ('auto', 'auto:<tag>', 'random', or int string).
        with_matrices: Also write DistanceMatrix and TimeMatrix into the instances.

    Returns:
        (file_count, strategies_run)
    """
    strategies = strategies or list(STRATEGY_SUFFIXES)
    count = 0
    for strategy in strategies:
        logger.info(f"Processing with {strategy} scoring strategy...")
        builder = partial(build_standardized, strategy=strategy, vehicle_ratio=vehicle_ratio,
                          seed_spec=seed, with_matrices=with_matrices)
        count += process_path(input_path, output_path, builder,
                              STRATEGY_SUFFIXES[strategy], label=strategy)
    return count, strategies


def _seed_spec(value):
    """argparse type for --seed; accepts auto, auto:<tag>, random, or an integer."""
    if value in ('auto', 'random') or value.startswith('auto:'):
        return value
    try:
        int(value)
    except ValueError:
        raise argparse.ArgumentTypeError(
            f"must be 'auto', 'auto:<tag>', 'random', or an integer, got: {value}")
    return value


def add_scoring_args(parser):
    """Add the scoring-related CLI arguments shared by json2std and sintef2std."""
    parser.add_argument('--score-strategy', choices=list(STRATEGY_SUFFIXES), default=None,
                        help='Scoring strategy to use (default: creates both normal and characteristics)')
    parser.add_argument('--vehicle-ratio', type=float, default=DEFAULT_VEHICLE_RATIO,
                        help='Ratio to adjust fleet size (e.g., 0.5=half vehicles, 1.5=50%% more). '
                             f'Applied to best-known vehicle count. Default: {DEFAULT_VEHICLE_RATIO} (thesis setting).')
    parser.add_argument('--seed', type=_seed_spec, default='auto',
                        help='Random seed. "auto"=deterministic from instance name, '
                             '"auto:<tag>"=deterministic with salt (e.g. auto:test_v1), '
                             '"random"=truly random, or an integer. Default: auto')
    parser.add_argument('--with-matrices', action='store_true',
                        help='Also write DistanceMatrix and TimeMatrix (large files). By default only '
                             'Coordinates are written and the solver computes the distances.')
    parser.add_argument('-v', '--verbose', action='store_true',
                        help='Print per-file details')


def main():
    parser = argparse.ArgumentParser(
        description='Convert JSON intermediate format to standardized SISRs input format',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=OPTIONS_HELP,
    )
    parser.add_argument('input_path', help='Input JSON file or folder')
    parser.add_argument('output_path', help='Output file or folder')
    add_scoring_args(parser)
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO if args.verbose else logging.WARNING)

    strategies = [args.score_strategy] if args.score_strategy else None
    try:
        count, strategies_run = convert(args.input_path, args.output_path,
                                        strategies, args.vehicle_ratio, args.seed, args.with_matrices)
    except ValueError as e:
        sys.exit(f"error: {e}")
    print(f"Standardized conversion: {count} files ({', '.join(strategies_run)})")


if __name__ == '__main__':
    main()
