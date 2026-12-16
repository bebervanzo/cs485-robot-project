from pathlib import Path
import math
import unittest
from tiago_patrol.routes import read_waypoints, make_route
from tiago_patrol.summarize_results import collect, rows

ROOT = Path(__file__).resolve().parents[1]
WAYPOINTS = ROOT / "config" / "valid_waypoints.csv"


class OfflineTests(unittest.TestCase):
    def test_expected_waypoints_and_nonoverlapping_routes(self):
        pts = read_waypoints(WAYPOINTS)
        one = make_route(WAYPOINTS, "tiago1", seed=42)
        two = make_route(WAYPOINTS, "tiago2", seed=42)
        self.assertEqual((len(one), len(two)), (3, 4))
        self.assertEqual(set(one) | set(two), set(pts))
        self.assertFalse(set(one) & set(two))
        self.assertEqual(one, make_route(WAYPOINTS, "tiago1", seed=42))
        self.assertEqual(set(make_route(WAYPOINTS, "tiago1", robots=1, seed=42)), set(pts))

    def test_route_order_changes_with_seed(self):
        # A reproducible seed controls visit order; it does not hard-code one route.
        for robot in ("tiago1", "tiago2"):
            orders = [make_route(WAYPOINTS, robot, seed=seed) for seed in range(20)]
            self.assertGreater(len({tuple(order) for order in orders}), 1)
            self.assertTrue(all(set(order) == set(orders[0]) for order in orders))

    def test_paper_results(self):
        files = sorted((ROOT / "evaluation" / "data").glob("*.csv"))
        summary = {r[0]: r[1:] for r in rows(collect(files))}
        for robot, mean, sd, good, bad, attempts in [
            ("tiago1", 23.68, .11, 2, 4, 6),
            ("tiago2", 61.22, 42.04, 6, 2, 8),
            ("Combined", 51.83, 39.55, 8, 6, 14),
        ]:
            avg, std, reached, missed, total = summary[robot]
            self.assertEqual(f"{avg:.2f}", f"{mean:.2f}")
            self.assertEqual(f"{std:.2f}", f"{sd:.2f}")
            self.assertEqual((reached, missed, total), (good, bad, attempts))


if __name__ == "__main__":
    unittest.main()
