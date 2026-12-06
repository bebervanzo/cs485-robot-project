import unittest

from scheduler import assign_routes


class TestScheduler(unittest.TestCase):

    def test_waypoints_are_assigned_to_both_robots(self):
        waypoints = [
            (1.0, 1.0),
            (2.0, 2.0),
            (3.0, 3.0),
            (4.0, 4.0),
        ]

        routes = assign_routes(waypoints, ["tiago1", "tiago2"])

        self.assertEqual(routes["tiago1"], [(1.0, 1.0), (3.0, 3.0)])
        self.assertEqual(routes["tiago2"], [(2.0, 2.0), (4.0, 4.0)])


if __name__ == "__main__":
    unittest.main()
