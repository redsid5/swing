# Changelog

## 0.1.0

The first release. It has only been run in simulation, never on a physical robot.

- One core for drones and wheeled robots: planning, routes round no-go zones, a separate safety guard, signed logs and replays
- Eight job types, each with parts that stand in for each other when one fails
- A built-in simulator, and a driver for ArduPilot copters and rovers
- Signed remote commands
- Planning by any language model, checked before and during the run
- 2.0 features: a fleet that shares one job, and battery use learned from logs

### Fixed in the audit before release

- A vehicle that refused commands for a few seconds could be sent home in a straight line through a keep-out zone. It now gets 30 seconds to answer, and comes down where it is if a straight line home isn't clear
- A slow function passed to `robot.every` held up the safety watch. Plain functions now run in their own thread
- A mission name containing `../` could put the log outside `runs/`
- Two runs in the same second used the same log name, and the second one failed
- Mission files saved by Windows Notepad didn't open
- `from swing import *` failed
- `pip install "swing-drone[mavlink]"` left out what USB and serial ports need
- The ArduPilot driver and several guard rules had no automatic tests. They do now
- Clearer errors for a missing mission file, misspelled settings, and an area outside the fence
