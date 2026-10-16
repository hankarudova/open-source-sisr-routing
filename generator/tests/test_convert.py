"""
Tests for the SINTEF -> JSON -> standardized converters.

Run from the repository root: python -m unittest discover generator/tests
"""

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

GENERATOR_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(GENERATOR_DIR.parent))

from generator import json2std, sintef2json

FIXTURES = Path(__file__).parent / "fixtures"
MINI = FIXTURES / "mini.txt"
EXPECTED = FIXTURES / "expected"
EXPECTED_WITH_MATRICES = FIXTURES / "expected_with_matrices"
VARIANTS = ("mini_n.json", "mini_c.json")


def two_step(tmp, **kwargs):
    """Convert the fixture through both stages; return the output folder."""
    inter, out = Path(tmp) / "json", Path(tmp) / "std"
    sintef2json.convert(str(MINI), str(inter / "mini.json"))
    json2std.convert(str(inter / "mini.json"), str(out / "mini.json"), **kwargs)
    return out


def scores(path):
    return [r["Score"] for r in json.loads(path.read_text(encoding="utf-8"))["Requests"]]


class GoldenFileTest(unittest.TestCase):
    def test_output_matches_committed_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = two_step(tmp)
            for name in VARIANTS:
                self.assertEqual((out / name).read_bytes(), (EXPECTED / name).read_bytes(), name)

    def test_output_with_matrices_matches_committed_files(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = two_step(tmp, with_matrices=True)
            for name in VARIANTS:
                self.assertEqual((out / name).read_bytes(),
                                 (EXPECTED_WITH_MATRICES / name).read_bytes(), name)

    def test_matrices_are_the_only_difference(self):
        for name in VARIANTS:
            full = json.loads((EXPECTED_WITH_MATRICES / name).read_text(encoding="utf-8"))
            slim = json.loads((EXPECTED / name).read_text(encoding="utf-8"))
            self.assertEqual(full.pop("DistanceMatrix"), full.pop("TimeMatrix"))
            self.assertEqual(list(full.items()), list(slim.items()))

    def test_one_step_equals_two_step(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "mini.json"
            done = subprocess.run([sys.executable, str(GENERATOR_DIR / "sintef2std.py"), str(MINI), str(out)],
                                  capture_output=True, text=True)
            self.assertEqual(done.returncode, 0, done.stderr)
            for name in VARIANTS:
                self.assertEqual((Path(tmp) / name).read_bytes(), (EXPECTED / name).read_bytes(), name)


class SeedTest(unittest.TestCase):
    def test_same_seed_same_bytes(self):
        with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
            first, second = two_step(a, seed="auto:x"), two_step(b, seed="auto:x")
            self.assertEqual((first / "mini_n.json").read_bytes(), (second / "mini_n.json").read_bytes())

    def test_different_seeds_differ(self):
        results = []
        for seed in ("auto", "auto:tagA", "auto:tagB", "123"):
            with tempfile.TemporaryDirectory() as tmp:
                results.append(tuple(scores(two_step(tmp, seed=seed) / "mini_n.json")))
        self.assertEqual(len(set(results)), len(results))

    def test_vehicle_ratio_does_not_change_scores(self):
        with tempfile.TemporaryDirectory() as a, tempfile.TemporaryDirectory() as b:
            quarter, full = two_step(a, vehicle_ratio=0.25), two_step(b, vehicle_ratio=1.0)
            self.assertEqual(scores(quarter / "mini_c.json"), scores(full / "mini_c.json"))


class MalformedInputTest(unittest.TestCase):
    def rows(self):
        return MINI.read_text(encoding="utf-8").splitlines()

    def assert_rejected(self, lines, expected_message):
        with tempfile.TemporaryDirectory() as tmp:
            bad = Path(tmp) / "bad.txt"
            bad.write_text("\n".join(lines) + "\n", encoding="utf-8")
            with self.assertRaises(ValueError) as ctx:
                sintef2json.parse_sintef(str(bad))
            self.assertIn("bad.txt", str(ctx.exception))
            self.assertIn(expected_message, str(ctx.exception))

    def test_empty_file(self):
        self.assert_rejected([], "empty file")

    def test_missing_header(self):
        self.assert_rejected(self.rows()[1:], "expected 3 columns")

    def test_truncated_row(self):
        rows = self.rows()
        rows[3] = "\t".join(rows[3].split()[:5])
        self.assert_rejected(rows, "expected 9 columns")

    def test_non_integer_value(self):
        rows = self.rows()
        rows[3] = rows[3].replace("616", "6.5")
        self.assert_rejected(rows, "non-integer")

    def with_field(self, task_no, column, value):
        """Fixture rows with one column of one task replaced (row 0 is the header)."""
        rows = self.rows()
        parts = rows[task_no + 1].split()
        parts[column] = str(value)
        rows[task_no + 1] = "\t".join(parts)
        return rows

    def test_missing_row_breaks_numbering(self):
        rows = self.rows()
        del rows[2]
        self.assert_rejected(rows, "expected 1")

    def test_depot_with_demand(self):
        self.assert_rejected(self.with_field(0, 3, 5), "must be the depot")

    def test_customer_with_zero_demand(self):
        self.assert_rejected(self.with_field(4, 3, 0), "only the depot may")

    def test_delivery_without_pickup(self):
        # task 7 is the delivery of task 1; clear its pickup reference
        self.assert_rejected(self.with_field(7, 7, 0), "does not point back")

    def test_reference_out_of_range(self):
        self.assert_rejected(self.with_field(1, 8, 99), "references missing delivery")

    def test_pair_not_pointing_back(self):
        self.assert_rejected(self.with_field(1, 8, 6), "does not point back")

    def test_demand_does_not_cancel(self):
        self.assert_rejected(self.with_field(7, 3, -31), "does not cancel out")


if __name__ == "__main__":
    unittest.main()
