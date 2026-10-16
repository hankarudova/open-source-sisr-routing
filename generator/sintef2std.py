"""
Convert SINTEF PDPTW format directly to standardized SISRs input format.

One-step wrapper chaining sintef2json and json2std through a temporary
intermediate directory.

Usage: python sintef2std.py <input_folder_or_file> <output_folder_or_file> [options]

Accepts the same options as json2std.py (--score-strategy, --vehicle-ratio,
--seed, --with-matrices, -v). Run with -h for details.
"""

import argparse
import logging
import sys
import tempfile
from pathlib import Path

# allow running as a script from any working directory
_ROOT = str(Path(__file__).resolve().parent.parent)
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

from generator import json2std, sintef2json


def convert(input_path, output_path, strategies=None,
            vehicle_ratio=json2std.DEFAULT_VEHICLE_RATIO, seed='auto', with_matrices=False):
    """Convert a SINTEF file or folder; returns (file_count, strategies_run)."""
    with tempfile.TemporaryDirectory(prefix="sintef2std_") as tmp:
        intermediate = Path(tmp) / "json"
        intermediate.mkdir()

        sintef2json.convert(input_path, str(intermediate))

        # Single-file input: stage 2 reads the one intermediate file so
        # output_path keeps file semantics in json2std.
        if Path(input_path).is_file():
            stage2_input = intermediate / (Path(input_path).stem + ".json")
        else:
            stage2_input = intermediate

        return json2std.convert(str(stage2_input), output_path,
                                strategies, vehicle_ratio, seed, with_matrices)


def main():
    parser = argparse.ArgumentParser(
        description='Convert SINTEF PDPTW format directly to standardized SISRs input format',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=json2std.OPTIONS_HELP,
    )
    parser.add_argument('input_path', help='Input SINTEF file or folder')
    parser.add_argument('output_path', help='Output file or folder')
    json2std.add_scoring_args(parser)
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO if args.verbose else logging.WARNING)

    strategies = [args.score_strategy] if args.score_strategy else None

    try:
        count, strategies_run = convert(args.input_path, args.output_path,
                                        strategies, args.vehicle_ratio, args.seed, args.with_matrices)
    except ValueError as e:
        sys.exit(f"error: {e}")

    print(f"Standardized conversion: {count} files ({', '.join(strategies_run)})")


if __name__ == "__main__":
    main()
