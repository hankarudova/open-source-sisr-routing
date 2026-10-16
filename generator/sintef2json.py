"""
Convert SINTEF PDPTW format to JSON intermediate format

Usage: python sintef2json.py <input_folder_or_file> <output_folder_or_file>
"""

import argparse
import json
import logging
import sys
from pathlib import Path

# allow running as a script from any working directory
_ROOT = str(Path(__file__).resolve().parent.parent)
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

from generator.batch import process_path


TASK_FIELDS = ("task_no", "x", "y", "demand", "earliest", "latest", "service", "pickup", "delivery")


def _parse_ints(line, expected, filepath, line_no):
    parts = line.split()
    if len(parts) != expected:
        raise ValueError(f"{filepath}:{line_no}: expected {expected} columns, got {len(parts)}")
    try:
        return [int(p) for p in parts]
    except ValueError:
        raise ValueError(f"{filepath}:{line_no}: non-integer value in '{line}'") from None


def validate_tasks(tasks, filepath):
    """Check depot, numbering and pickup/delivery pairing; raise ValueError on the first problem."""
    if not tasks:
        raise ValueError(f"{filepath}: no task rows")
    for i, t in enumerate(tasks):
        # json2std indexes coordinates and the distance matrix by task_no
        if t["task_no"] != i:
            raise ValueError(f"{filepath}: task_no {t['task_no']} at row {i}, expected {i}")
    if tasks[0]["demand"] != 0:
        raise ValueError(f"{filepath}: task 0 must be the depot (demand 0)")

    for t in tasks[1:]:
        no = t["task_no"]
        if t["demand"] == 0:
            raise ValueError(f"{filepath}: task {no} has demand 0, only the depot may")
        # pickup rows name their delivery sibling, delivery rows name their pickup
        own, back = ("delivery", "pickup") if t["demand"] > 0 else ("pickup", "delivery")
        sibling = t[own]
        if not 0 < sibling < len(tasks):
            raise ValueError(f"{filepath}: task {no} references missing {own} task {sibling}")
        if tasks[sibling][back] != no:
            raise ValueError(f"{filepath}: task {no} names {own} {sibling}, "
                             f"but task {sibling} does not point back")
        if tasks[sibling]["demand"] != -t["demand"]:
            raise ValueError(f"{filepath}: demand of tasks {no} and {sibling} does not cancel out")


def parse_sintef(filepath):
    """Parse one SINTEF instance file into the intermediate JSON string."""
    with open(filepath, encoding='utf-8') as file:
        lines = [(no, line.strip()) for no, line in enumerate(file, start=1) if line.strip()]
    if not lines:
        raise ValueError(f"{filepath}: empty file")

    header_no, header = lines[0]
    vehicles, capacity, speed = _parse_ints(header, 3, filepath, header_no)
    tasks = [dict(zip(TASK_FIELDS, _parse_ints(line, len(TASK_FIELDS), filepath, no)))
             for no, line in lines[1:]]
    validate_tasks(tasks, filepath)

    return json.dumps({
        "meta": {"vehicles": vehicles, "capacity": capacity, "speed": speed},
        "tasks": tasks
    }, indent=2)


def convert(input_path, output_path):
    """
    Convert a SINTEF file or folder to intermediate JSON.

    Returns:
        Number of files written.
    """
    return process_path(input_path, output_path, parse_sintef)


def main():
    parser = argparse.ArgumentParser(
        description='Convert SINTEF PDPTW format to JSON intermediate format')
    parser.add_argument('input_path', help='Input SINTEF file or folder')
    parser.add_argument('output_path', help='Output file or folder')
    parser.add_argument('-v', '--verbose', action='store_true',
                        help='Print per-file details')
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO if args.verbose else logging.WARNING)
    try:
        count = convert(args.input_path, args.output_path)
    except ValueError as e:
        sys.exit(f"error: {e}")
    print(f"JSON conversion: {count} files")


if __name__ == '__main__':
    main()
