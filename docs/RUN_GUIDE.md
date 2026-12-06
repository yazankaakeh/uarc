# UARC — Run Guide

How to start and operate the system. Last updated 2026-12-05.

UARC runs entirely in simulation on one Windows 11 laptop, inside the WSL2 distro `Ubuntu-24.04`. Everything can be operated from a browser page, the Control Center, at `http://localhost:8080`.

## What you need

| Item | Value |
| --- | --- |
| Laptop | Windows 11 Pro, Intel i7-13650HX, 64 GB RAM, RTX 3050 6 GB |
| WSL2 | distro `Ubuntu-24.04`, 32 GB RAM and 12 CPUs assigned |
| Workspace | `~/uarc_ws` (git repo `yazankaakeh/uarc`, private) |
| Robot software | ROS 2 Jazzy, Gazebo Harmonic 8.15, PX4 v1.17.0 SITL, Micro XRCE-DDS Agent v2.4.3 |
| AI | PyTorch 2.11 with CUDA, Ultralytics 8.4, YOLO11n weights in `~/uarc_ws/models` |

A fresh machine is installed with the scripts in `setup/`, in the order given in [INSTALLATION.md](INSTALLATION.md). `bash scripts/verify_environment.sh` then checks the installation (16 checks).

## Quick start

1. Open PowerShell on Windows and enter the distro: `wsl -d Ubuntu-24.04`
2. Start the Control Center: `bash ~/uarc_ws/scripts/run_gui.sh`
3. Open `http://localhost:8080` in a browser on Windows.
4. In the **Simulation** card choose Rover or Drone (PX4), pick the options, and press **Start**.
5. Wait until the status at the top changes from "no stack" to the running platform. The drone takes about 30 s longer, because PX4 has to boot.
6. Press **Stop all** before switching platform or closing the page.

The terminal that runs `run_gui.sh` must stay open. `Ctrl-C` in it closes the Control Center.

## Simulation options

The options are chosen before **Start**; changing one needs **Stop all** and a new start.

| Option | Choices | When to use which |
| --- | --- | --- |
| Platform | Rover · Drone (PX4) | Same missions and same AI core on both |
| Gazebo window | on · off | Off (headless) is faster and is required for measurements |
| Auto-start demo mission | on · off | On drives two waypoints and searches for the red target |
| Detector | colour · YOLO11n | Colour is fast but cannot tell shapes, so targets have no value. YOLO11n recognises cube, cylinder and sphere, and is needed for a real value mission |
| Localization (rover) | ground truth · SLAM · wheel odometry | Ground truth isolates perception and planning. SLAM is the realistic setting |
| Cameras (rover) | 1 front · 4 = 360° | Four cameras map better and cost about twice the compute |
| Camera (drone) | downward + rover arena · front + red target · none | Downward is the one for value missions |

The **Camera** card shows the live image with green detection boxes. With the 360° rig it shows the four cameras together (front, back, left, right). With the downward drone camera the image is plain grey until the drone has taken off, because the camera is looking at the ground from a few centimetres.

## Scenarios and the value mission

A value mission makes the robot explore, find the red targets, and collect the most reward it can inside a time budget. Rewards are cube 10, cylinder 20 and sphere 50 points.

1. Start the simulation with **Detector = YOLO11n**.
2. In the **Scenario** card set a seed, the number of obstacles and the number of targets, then press **Random world**. The same seed always gives the same world. A tool (Obstacle, Cube, Cylinder, Sphere, Erase) followed by a click on the map edits the world by hand.
3. Choose the planner: **value-aware** (searches all visiting orders) or **nearest-first** (the greedy baseline).
4. Set the time budget in seconds. 180 s is the default in the page; the benchmarks use 150 s for the rover and 75 s for the drone.
5. Leave **adaptive** ticked for random worlds. The rover then picks its survey points from its own lidar map and checks weak sightings up close. It applies to the rover only.
6. Press **Start** in the Value mission row. The steps Explore › Check sightings › Collect › Done show the progress.

**Reading the map**

| Mark | Meaning |
| --- | --- |
| Red shape with a number | Real target and its value (ground truth; the robot does not know it) |
| Gold ring | Target the robot confirmed: at least 20 detections from 2 places |
| Faint dashed ring | Possible sighting, not confirmed; the robot ignores it |
| Green ring | Collected |
| Grey box | Obstacle |
| Blue circle | Place the robot stopped to look around |
| Green line | Path driven |

In drone mode the map draws targets only. Obstacles and walls are hidden on purpose, because the drone flies at 5 m and the obstacles are 0.5 m high. They still exist in Gazebo, and the Scenario line still counts them (for example "10 obstacles · 5 targets").

The **Truth / Robot's map** switch compares the real world with what the rover's lidar has seen so far.

## Control modes and E-STOP

The vehicle obeys one command source at a time, by a fixed priority: E-STOP > local operator > remote operator > AI.

| Mode | What moves the vehicle |
| --- | --- |
| HOLD | Nothing. This is the mode after start |
| MANUAL | The operator: arrows or WASD in the page, Space stops; Take off / Land for the drone |
| AUTONOMOUS | The mission. Mission goals move the robot only in this mode |
| E-STOP | Rover: motors stop. Drone: PX4 lands; the motors are not cut in the air |

- Hotkey **X** triggers E-STOP from anywhere in the page. E-STOP can only be left through HOLD.
- Tick **enable keyboard / pad** and switch to MANUAL before driving.
- An operator command overrides the AI at once.
- If the page closes or the link drops for 0.5 s, the watchdog puts the vehicle in HOLD.

## Command line

Every command runs inside `Ubuntu-24.04` after:

```bash
source /opt/ros/jazzy/setup.bash && source ~/uarc_ws/install/setup.bash
```

| Task | Command |
| --- | --- |
| Control Center | `bash ~/uarc_ws/scripts/run_gui.sh` |
| Rover with Gazebo window and demo mission | `~/uarc_ws/scripts/run_rover_sim.sh headless:=false mission:=true` |
| Rover with YOLO | `ros2 launch uarc_bringup rover_sim.launch.py backend:=yolo` |
| Drone demo mission | `~/uarc_ws/scripts/run_drone_sim.sh gui mission` |
| Drone with downward camera | `~/uarc_ws/scripts/run_drone_sim.sh gui nomission gz_x500_mono_cam_down` |
| Keyboard teleoperation | `ros2 run uarc_core keyboard_teleop` (m MANUAL, o AUTONOMOUS, h HOLD, x E-STOP) |
| Stop everything | `bash ~/uarc_ws/scripts/stop_all.sh` |
| Rebuild after a code change | `cd ~/uarc_ws && colcon build --symlink-install` |

**Measurements.** Each script starts its own fresh simulations and writes to `results/`. The **Measure** tab of the Control Center runs the common ones without a terminal.

| Result | Command (from `~/uarc_ws`) |
| --- | --- |
| Missions | `bash scripts/run_trials.sh rover-mission 26` · `drone-mission 26` |
| Drone E-STOP and override | `bash scripts/run_trials.sh drone-control 20` |
| Detection: dataset, training, evaluation | `bash scripts/run_trials.sh scene-all` |
| Localization | `bash scripts/run_trials.sh rover-mission-slam` · `rover-mission-wheel` |
| Rover value bench | `bash scripts/run_trials.sh value-bench` |
| Adaptive exploration bench | `bash scripts/run_trials.sh adaptive-bench` |
| Drone value bench | `bash scripts/run_trials.sh aerial-dataset` · `aerial-train` · `drone-value-bench` |
| 360° rig | `bash scripts/run_cam360.sh` |
| Embedded profiles | `bash scripts/run_embedded.sh "desktop jetson pi pi_tuned" "201 202 203"` |
| Software reuse | `python3 scripts/compute_reuse.py` |
| Summary table | `python3 scripts/summarize_results.py` (writes `results/summary.csv`) |

`value-bench` overwrites the official `vm_*` results. `git checkout -- results/` restores them.

## Common problems

| Symptom | Cause | Fix |
| --- | --- | --- |
| Page shows "UI offline" | `run_gui.sh` is not running | Start it again in WSL |
| Start does nothing, or PX4 says "gz_bridge: Task already running" | Processes or lock files left from an earlier run | `bash scripts/stop_all.sh`, then Start |
| Robot ignores the mission | Mode is HOLD or MANUAL | Switch to AUTONOMOUS |
| Robot stuck after E-STOP | E-STOP is latched | Press HOLD, then the mode you want |
| Targets show "value ?" and each counts 10 pts | Colour detector cannot tell shapes | Restart the simulation with Detector = YOLO11n |
| No obstacles on the map | Drone mode hides them | Expected; switch to Rover to see them |
| Camera image plain grey (drone) | Downward camera while on the ground | Take off |
| With SLAM, old obstacles affect driving after Random world | slam_toolbox keeps its internal map | Stop all and start the simulation again |
| Simulation slow | Gazebo window open; sensors render on the CPU | Untick the Gazebo window |

[TROUBLESHOOTING.md](TROUBLESHOOTING.md) covers installation problems on Windows, WSL2, Gazebo and PX4.
