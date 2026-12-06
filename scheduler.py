import csv


def load_waypoints(csv_path):
    waypoints = []

    with open(csv_path, newline="") as file:
        for row in csv.reader(file):
            try:
                x, y = float(row[0]), float(row[1])
                waypoints.append((x, y))
            except (ValueError, IndexError):
                # Skips headers or malformed rows
                continue

    return waypoints


def assign_routes(waypoints, robot_names):
    routes = {robot: [] for robot in robot_names}

    for index, waypoint in enumerate(waypoints):
        robot = robot_names[index % len(robot_names)]
        routes[robot].append(waypoint)

    return routes
