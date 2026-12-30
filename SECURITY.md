# Security and safety

## Report a problem

Use **Security > Report a vulnerability** on GitHub. If that button isn't there, open an issue that asks for a private contact, and leave the details out.

## What Swing protects

| Risk | Protection |
|---|---|
| Someone sends the robot commands | Commands are signed with HMAC-SHA256, name the robot they are for, expire after 5 seconds and work once |
| A key leaks | Each person has their own key, limited to the commands you allow. Remove that key and restart |
| A key file is readable by others | Swing refuses to load it |
| An AI model gives a harmful plan, or was tricked into one | Plans are plain data, checked against your limits. The guard then checks every move |
| A log is edited afterwards | Lines are chained. Set `SWING_LOG_KEY` so the chain can't be rebuilt without it |
| A typo in the mission file | Unknown settings and out-of-range limits are errors |

## What it doesn't protect

No software is impossible to break into. Swing does not cover:

- **Reading your messages.** Commands are signed, not hidden. Use an encrypted link.
- **Jamming and GPS spoofing.** Lost GPS is handled. A convincing fake position is not.
- **The computer it runs on.** Anyone with access to it can control the robot.
- **An unsigned MAVLink link.** MAVLink accepts commands from anyone by default. Turn on signing on the vehicle and set `SWING_MAVLINK_KEY`. ArduPilot doesn't enforce signing on its USB port, so guard that port.
- **A cut-off log.** Swing says when a log ends too early, but it can't recover what is missing.

## Before a real robot moves

1. Set the vehicle's own fence, failsafes and battery limits. Swing is a second layer.
2. Run the exact mission in ArduPilot's simulator.
3. First run: propellers off or wheels off the ground. Then a small area, low and slow.
4. Keep a person ready to take over, and test that taking over works.
5. Follow the rules where you are. Drones usually need registration and a licensed pilot for work.
6. Around people, a ground robot needs a certified scanner or bumper wired to its motors. Software alone is not enough.

Swing is for civilian work. Please don't use it on weapons or to follow people.
