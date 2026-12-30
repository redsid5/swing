[![SWING. Build once. Adapt everywhere.](docs/site/card.jpg)](https://redsid5.github.io/swing/)

# Swing

**[See it move](https://redsid5.github.io/swing/)**

Say what your robot is for, and get the mission software for it.

Every robotics team writes the same things before the interesting part: mission planning, geofencing, battery rules, coming home safely, tracking, logs, a simulator. Swing is that part, already written and tested. One core runs drones and wheeled robots. You bring the hardware and the thing that makes your robot special.

```python
import swing

print(swing.run("swing.toml"))
```

## Try it

Needs Python 3.11 or newer. The core has no other dependencies.

```
pip install "git+https://github.com/redsid5/swing"

swing new sweeper --job floor_cleaning
cd sweeper
swing run
swing log runs/*.jsonl --replay replay.html
```

That runs a full mission in the built-in simulator and writes a page that replays it. Swap `floor_cleaning` for `inspection`, `mapping`, `security`, `search`, `cleaning`, `delivery` or `transport`.

Not sure what your robot needs? Ask:

```
$ swing needs cleaning --have sonar
cleaning: Spray panels, roofs or fields

  ok       ranging   lidar or sonar, to hold a safe gap when working close to a surface
  MISSING  spraying  sprayer or backup_sprayer, to do the cleaning
  extra    imaging   rgb_camera, to check the result
```

## Why it's called Swing

Each ability a job needs has **anchors**: the parts that can provide it, best first. When one fails, Swing moves to the next, like letting go of one rope and catching another.

```python
def setup(robot: swing.Robot) -> None:
    robot.attach("rgb_camera", take_photo)
    robot.attach("thermal_camera", take_thermal)   # used if the first one dies
    robot.every(0.1, look_for_obstacles)           # runs alongside the mission

swing.run("swing.toml", setup=setup)
```

A part that errors or hangs gets one more try. Then Swing moves to the next anchor and redoes the same stop, so no work is skipped. If nothing is left for an essential ability, the robot comes home.

## What adapts while it runs

| What changes | What Swing does |
|---|---|
| A sensor or tool fails | Moves to the next anchor, or comes home |
| Something is in the way | `robot.avoid(position, radius)` adds it to the map and the route bends round it |
| Wind picks up | Slows down, then comes home if it passes your limit |
| The battery drains faster than expected | Re-measures it and turns back earlier |
| GPS or localization is lost | Drones land. Ground robots stop |
| A drone in a fleet drops out | The others finish its share |
| A person takes the controls | Swing lets go at once |

## AI planning, inside a fence

Give Swing any function that sends a prompt to a language model and returns text:

```python
swing.run("swing.toml", ai=ask_my_model)
```

The model proposes waypoints for the `goal` in your mission file. It never reaches the hardware. Its answer is parsed as plain data and checked against the fence, no-go zones and height limits. A bad plan is sent back once with the reason. If it's still bad, or the model is offline, Swing uses its built-in pattern.

While the robot moves, a separate guard checks every move and every telemetry update. It doesn't know AI exists, and it can only make a run end sooner. Swing isn't tied to any AI company and needs no account.

See [ARCHITECTURE.md](docs/ARCHITECTURE.md) for how the pieces fit.

## What works today

| | Status | How it was checked |
|---|---|---|
| Core: planning, guard, routes, anchors, tasks, logs | Implemented | Unit tests, plus 160 randomized runs with random faults that check the robot's true position |
| Drones on ArduPilot | Implemented, **simulator only** | Flown on ArduPilot Copter 4.6.3 in its own simulator, including GPS loss and pilot takeover. The driver is also tested automatically against a stand-in |
| Rovers on ArduPilot | Implemented, **simulator only** | Driven on ArduPilot Rover from the same source, same faults |
| Indoor cleaning robot | **Simulated** | Built-in simulator. Needs a driver for your base |
| Industrial robot and task ordering | **Simulated** indoors | Built-in simulator indoors, ArduPilot Rover outdoors |
| Several drones on one job (2.0) | **Simulated** | Built-in simulator, with a drone failing part way |
| Learning battery use from logs (2.0) | **Simulated** | Built-in simulator |
| AI planning | Experimental | Hostile, broken and slow answers are tested. No live model is part of the tests |
| PX4, ROS 2 / Nav2, VDA 5050 fleets | Planned | |
| Sharing tasks across a ground fleet | Planned | |

**Swing has not been on real hardware yet.** It is not certified, and it doesn't replace a certified safety scanner, a bumper wired to the motors, or a pilot. Read [SECURITY.md](SECURITY.md) before you connect a real robot.

## Moving to real hardware

On a vehicle running ArduPilot, add the driver:

```
pip install "swing-drone[mavlink] @ git+https://github.com/redsid5/swing"
```

and change one line:

```toml
driver = "mavlink:/dev/ttyACM0"
```

For anything else, write a driver. It's [one small class](src/swing/drivers/base.py): connect, telemetry, go to, hold, land or stop. Everything above it stays the same.

## Swing 2.0

When one drone isn't enough:

```
swing upgrade            # same mission file, same code
swing learn swing.toml runs/*.jsonl
```

2.0 adds a fleet that shares one job, with each drone at its own height and nobody over anyone else's pad. It also learns how long your battery really lasts. Your mission file, equipment and drivers carry over.

## How it compares

[PX4](https://px4.io) and [ArduPilot](https://ardupilot.org) keep the vehicle stable. Swing sits above them. [Aerostack2](https://aerostack2.github.io) covers similar ground for drones and much more, on ROS 2. Pick it if you already live in ROS 2 or need swarms in real flight today. Pick Swing if you want a prototype this week, in plain Python, with the safety rules already there.

## Contributing

Drivers and job types are the best place to start. See [CONTRIBUTING.md](CONTRIBUTING.md), and [CHANGELOG.md](CHANGELOG.md) for what has changed.

Created by Siddartha Reddy Munugala. Apache 2.0: use it in your product, and keep the [NOTICE](NOTICE).
