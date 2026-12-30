"""An indoor cleaning robot meets two boxes that aren't on its map.

python examples/obstacles.py
"""

from pathlib import Path

import swing
from swing import simtime
from swing.config import LOCAL, parse
from swing.drivers import SimRover
from swing.log import read
from swing.replay import page

config = parse(
    {
        "name": "sweeper",
        "job": "floor_cleaning",
        "units": "metres",
        "home": [0, 0],
        "fence": [[-1, -1], [9, -1], [9, 6], [-1, 6]],
        "area": [[1, 1], [8, 1], [8, 5], [1, 5]],
        "keep_out": [[[4, 2], [5, 2], [5, 4], [4, 4]]],
        "hardware": ["lidar", "vacuum", "mop"],
    }
)

rover = SimRover(LOCAL.origin, obstacles=[(2.5, 2.5, 0.3), (6.5, 3.2, 0.4)])
robot = swing.Robot(config, driver=rover)


def look(_: swing.Telemetry) -> None:
    """Your lidar code goes here. This one asks the simulator."""
    for centre, radius in rover.scan(reach=1.0):
        robot.avoid(centre, radius + 0.1)


def vacuum(_: swing.Position) -> None:
    if robot.guard.site.zones[1:]:  # breaks down once it has met the first box
        raise OSError("brush jammed")


robot.attach("vacuum", vacuum)
robot.every(0.1, look)
report = simtime.run(robot.run())
print(report.outcome, report.swings)
Path("obstacles.html").write_text(page([read(report.log)]), encoding="utf-8")
print("Open obstacles.html to watch it")
