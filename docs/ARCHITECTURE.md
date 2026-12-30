# Architecture

```
 swing.toml ──► config ──► planner ──► waypoints        planner = pattern, tasks or AI
                                          │
        your parts ──► rig (anchors) ──► robot ◄── gate ◄── signed commands
                                          │
                                        guard           every move and every update
                                          │
                                        driver          simulator, ArduPilot, or yours
                                          │
                                        robot hardware
```

## The pieces

| File | Job |
|---|---|
| `config.py` | Reads the mission. Unknown settings are errors, so a typo can't switch off a limit |
| `site.py`, `geo.py` | The fence, no-go zones and the shortest legal route between two points |
| `jobs.py` | What each kind of work needs, and its pattern |
| `tasks.py` | Orders named tasks: what must come first, then priority, then distance |
| `plan.py` | Pattern, task and AI planners. All return the same plain list of waypoints |
| `guard.py` | The safety rules |
| `rig.py` | Your equipment, and moving between anchors |
| `robot.py` | Runs a mission. The watch, the work and your own tasks run at the same time |
| `link.py` | Signed commands |
| `log.py`, `replay.py` | The track and every decision, in a chain that shows edits |
| `drivers/` | One interface, and the vehicles that implement it |
| `two.py` | Fleets and learning |
| `simtime.py` | Runs the simulator faster than real time, using the same code that runs for real |

## Decisions worth knowing

**The guard is separate from the planner.** It doesn't import the planner and doesn't know where a waypoint came from. Its alarms only go up: once it has asked for a landing, nothing can turn that back into a mission.

**Doubt means different things in the air and on the ground.** A drone that loses contact is told to return, because hovering drains the battery. A ground robot stops, because driving blind can hurt someone.

**Plans are data, never code.** An AI answer can only become a list of numbers that has passed the same checks as everything else.

**Your code can't hold up the guard.** Equipment and background functions run in their own threads. Only an `async` function shares the guard's loop.

**A person always wins.** If the vehicle's mode is changed by anyone but Swing, Swing stops sending commands.

**The simulator is honest about its size.** It moves in straight lines and has no aerodynamics or wheel slip. It tests decisions, not control. Use ArduPilot's simulator for vehicle behaviour.

**No dependencies in the core.** A robot's software should be easy to audit. The ArduPilot driver adds `pymavlink`.

## Add a kind of robot work

```python
from swing import Job, Need, register
from swing.jobs import sweep

register(Job(
    "weeding", "Pull weeds between crop rows",
    (Need("imaging", ("rgb_camera",), "to tell weeds from crops"),
     Need("pulling", ("arm",), "to do the work")),
    sweep, alt=0, speed=0.6, spacing=0.7,
    watch=("Mud and wheel slip",), layered=False, body="ground",
))
```

## Known limits

- Routes are straight lines between waypoints. There is no local planner and no moving-obstacle prediction.
- `robot.avoid` changes the route. It is not an emergency stop.
- ArduPilot copters only report wind when it is set up to estimate it. If the reported wind is exactly zero, Swing notes that in the log and the wind limit does nothing.
- If contact with a vehicle is lost, its own return takes over. That flies straight home and doesn't know about your no-go zones. If it can still be reached but refuses commands for 30 seconds, Swing only lets it do that when the straight line is clear. Otherwise it comes down where it is. Set the vehicle's fence and failsafes too.
- A fleet drone that has to land at once comes straight down through the heights below it.
- One process drives one fleet. Losing that process means relying on each vehicle's own failsafes.
