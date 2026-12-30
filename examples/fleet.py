"""Three drones share one job. One loses its battery early and the others finish its share.

python examples/fleet.py
"""

from pathlib import Path

from swing import Fleet, simtime
from swing.config import parse
from swing.drivers import SimDrone
from swing.log import read
from swing.replay import page

LAT, LON = 42.7794, -96.9292


def box(south: float, west: float, north: float, east: float) -> list[list[float]]:
    return [[south, west], [south, east], [north, east], [north, west]]


config = parse(
    {
        "name": "site-survey",
        "job": "inspection",
        "level": 2,
        "home": [LAT, LON],
        "fence": box(LAT - 0.0003, LON - 0.0013, LAT + 0.0016, LON + 0.0013),
        "area": box(LAT + 0.0002, LON - 0.0011, LAT + 0.0014, LON + 0.0011),
        "keep_out": [box(LAT + 0.0006, LON - 0.0004, LAT + 0.0009, LON)],
        "hardware": ["rgb_camera", "thermal_camera"],
        "fleet": [{"name": n, "home": [LAT, LON + i * 0.0003]} for i, n in enumerate(("one", "two", "three"))],
    }
)

drones = {pad.name: SimDrone(pad.home, seed=i) for i, pad in enumerate(config.fleet)}
drones["two"].faults.battery_leak = 0.002
report = simtime.run(Fleet(config, drivers=drones).run())
for run in report.runs:
    print(f"{run.robot}: {run.outcome}, {run.reason}, {run.visited} stops")
Path("fleet.html").write_text(page([read(run.log) for run in report.runs]), encoding="utf-8")
print("Open fleet.html to watch it")
