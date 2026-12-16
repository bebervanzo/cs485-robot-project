from glob import glob
from os.path import isfile
from setuptools import setup

PACKAGE = "tiago_patrol"
setup(
    name=PACKAGE,
    version="0.1.0",
    packages=[PACKAGE],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + PACKAGE]),
        ("share/" + PACKAGE, ["package.xml", "README.md"]),
        *[(f"share/{PACKAGE}/{folder}", [p for p in glob(f"{folder}/*") if isfile(p)])
          for folder in ("launch", "config", "maps", "worlds", "docs")],
        (f"share/{PACKAGE}/evaluation/data", glob("evaluation/data/*.csv")),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    maintainer="Multi-TIAGo Patrol team",
    maintainer_email="cahillt@sonoma.edu",
    description="Independent randomized waypoint patrols with two simulated TIAGo robots.",
    license="Not specified; contact the authors",
    entry_points={"console_scripts": [
        "patrol_demo = tiago_patrol.patrol_demo:main",
        "velocity_guard = tiago_patrol.velocity_guard:main",
        "ground_truth_localizer = tiago_patrol.ground_truth_localizer:main",
        "nav_startup = tiago_patrol.nav_startup:main",
        "summarize_results = tiago_patrol.summarize_results:main",
    ]},
)
