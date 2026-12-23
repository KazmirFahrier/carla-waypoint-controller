# Vehicle Waypoint Controller

Python implementation of a 2D waypoint-following controller for an autonomous driving simulation. The controller combines PID-based longitudinal speed tracking with Stanley-style lateral steering to follow a reference racetrack trajectory.

This is the final project of [Introduction to Self-Driving Cars](https://www.coursera.org/learn/intro-self-driving-cars) (University of Toronto, on Coursera). The course supplied the CARLA client, the waypoints, the grader and the outline of the `Controller2D` class. My work is the speed and steering control in `controller2d.py`.

## Project Contents

- `controller2d.py` - throttle, brake, and steering controller implementation. The gains and limits are at the top of the file.
- `test_controller.py` - unit tests for the controller. They need no simulator.
- `module_7.py` - CARLA simulation client for running the controller (from the course).
- `grade_c1m7.py` - local trajectory evaluation helper (from the course).
- `racetrack_waypoints.txt` - reference path and target speed profile (from the course).
- `reference_trajectory.txt` - the waypoints with ideal arrival times. It shows the output format. It is not a recorded run.
- `options.cfg` - plotting/runtime configuration.
- `project-brief.pdf` - project brief.

## Tests

```bash
python3 -m pip install -r requirements.txt
python3 -m pytest
```

## Running in CARLA

You need the course's build of CARLA 0.8, which includes the RaceTrack map.

1. Put this repository in a folder inside CARLA's `PythonClient` folder. `module_7.py` loads the `carla` package and the course's `live_plotter.py` from `PythonClient`.
2. Install the CARLA client's own packages from the `requirements.txt` that came with the simulator. In the course's download it is in the main `CarlaSimulator` folder. In the public CARLA 0.8.4 release it is in `PythonClient`. The client needs Python 3.5 or 3.6.
3. Start the simulator with a fixed time step, here 30 frames per second. On Windows, use `CarlaUE4.exe` instead of `./CarlaUE4.sh`.

   ```bash
   ./CarlaUE4.sh /Game/Maps/RaceTrack -windowed -carla-server -benchmark -fps=30
   ```

4. In a second terminal, run the controller from this folder:

   ```bash
   python3 module_7.py
   ```

5. The run is written to `controller_output/`. Grade it against the waypoints:

   ```bash
   python3 grade_c1m7.py racetrack_waypoints.txt controller_output/trajectory.txt
   ```

The evaluation checks path tracking and speed tracking against the waypoint profile. A waypoint counts as passed when the car comes within 3 m of it and is within 3 m/s of its target speed.
