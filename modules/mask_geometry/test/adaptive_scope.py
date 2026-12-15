import csv
import sys
import unittest
from collections import Counter, defaultdict


class AdaptiveScope(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cells = defaultdict(list)
        with open(sys.argv[1], newline="") as trials:
            for row in csv.DictReader(trials):
                key = tuple(float(row[k]) for k in ("angle", "side", "z", "sigma"))
                cls.cells[key].append(row)

    def check_cell(self, sigma, angle=30, side=32, z=1, minimum=0):
        key = angle, side, z, sigma
        groups = defaultdict(list)
        for row in self.cells[key]:
            groups[row["row"]].append(row)
        self.assertTrue(groups, key)
        for rows in groups.values():
            seeds = range(20 if sigma else 1)
            self.assertCountEqual([int(r["seed"]) for r in rows], seeds, key)
            passed = 0
            blocked = Counter()
            for row in rows:
                where = key, row["seed"]
                if row["blocked_reason"]:
                    blocked[row["blocked_reason"].split()[0]] += 1
                    continue
                self.assertLessEqual(float(row["error_m"]), 0.005 * max(1, float(row["true_z"])), where)
                if row["deg"]:
                    self.assertLessEqual(float(row["deg"]), 2, where)
                    self.assertEqual(row["passed"], "true", where)
                    passed += 1
            self.assertGreaterEqual(passed, minimum, (key, blocked))

    def test_no_wrong_output_across_grid(self):
        for angle, side, z, sigma in self.cells:
            self.check_cell(sigma, angle, side, z)

    def test_moderate_noise_keeps_accurate_planes(self):
        for sigma in (2, 3):
            with self.subTest(sigma=sigma):
                self.check_cell(sigma, minimum=19)

    def test_small_near_masks_never_return_wrong_geometry(self):
        for z in (0.3, 0.5, 0.75, 1):
            for angle in (0, 30, 60, 75):
                self.check_cell(2, angle, 16, z)

    def test_high_noise_never_returns_wrong_geometry(self):
        for sigma in (4, 5, 7.5, 10):
            self.check_cell(sigma)

    def test_low_noise_preserves_baseline_successes(self):
        for sigma in (0, 0.25, 0.5, 1):
            self.check_cell(sigma, minimum=20 if sigma else 1)
        for z, angles in ((0.75, (30, 60, 75)), (1, (0, 30, 60, 75))):
            for angle in angles:
                self.check_cell(1, angle, 16, z, minimum=20)


if __name__ == "__main__":
    unittest.main(argv=sys.argv[:1], verbosity=2)
