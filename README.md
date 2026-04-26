# Vehicle Waypoint Controller

Python implementation of a 2D waypoint-following controller for an autonomous driving simulation. The controller combines PID-based longitudinal speed tracking with Stanley-style lateral steering to follow a reference racetrack trajectory.

## Project Contents

- `controller2d.py` - throttle, brake, and steering controller implementation.
- `module_7.py` - CARLA simulation client for running the controller.
- `grade_c1m7.py` - local trajectory evaluation helper.
- `racetrack_waypoints.txt` - reference path and target speed profile.
- `trajectory.txt` - recorded controller trajectory output.
- `options.cfg` - plotting/runtime configuration.
- `project-brief.pdf` - project brief.

## Usage

Run the controller inside a compatible CARLA Python client environment:

```bash
python3 module_7.py
```

Evaluate a recorded trajectory against the reference waypoints:

```bash
python3 grade_c1m7.py racetrack_waypoints.txt trajectory.txt
```

The evaluation checks path tracking and speed tracking against the waypoint profile.
