"""Read the validated coordinates and build independent randomized routes."""
import csv
import random
from pathlib import Path

# The two waypoint sets used for the paper. Only their visiting order is random.
ASSIGNED = {
    "tiago1": [(-3., 3.), (0., 3.), (0., 0.)],
    "tiago2": [(4., 0.), (6., 2.), (6., -3.), (0., -3.)],
}


def read_waypoints(path):
    with Path(path).open(newline="") as handle:
        points = [(float(row["x"]), float(row["y"])) for row in csv.DictReader(handle)]
    if len(set(points)) != len(points) or set(points) != set(sum(ASSIGNED.values(), [])):
        raise ValueError("Waypoint file must contain the seven distinct validated points")
    return points


def make_route(path, robot, robots=2, seed=-1):
    points = read_waypoints(path)
    if robots not in (1, 2) or robot not in ASSIGNED or (robots == 1 and robot != "tiago1"):
        raise ValueError("Use tiago1 for baseline or tiago1/tiago2 for the two-robot method")
    route = list(points if robots == 1 else ASSIGNED[robot])
    rng = random.Random(None if seed < 0 else seed + (1 if robot == "tiago2" else 0))
    rng.shuffle(route)
    return route
