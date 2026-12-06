# A Reconfigurable Embedded AI Architecture for Ground and Aerial Robotic Platforms

**Yazan Kaakeh** · Graduate School, Bahçeşehir University (BAU), Istanbul, Türkiye · ARI5007 Embedded AI, Fall 2026–2027 · Instructor: Asst. Prof. Suzan Ureten

Version of 2026-12-06 (benchmarks repeated on 2026-12-05 and 2026-12-06).

## Abstract

Robot software is usually rewritten for each vehicle, even when the task is the same. This paper presents UARC (Universal AI Robotic Controller), a ROS 2 architecture in which one AI core drives both a differential-drive rover and a PX4 quadrotor. Perception, target mapping, value-aware mission planning and supervisory control are shared; only a thin adapter per vehicle differs. In Gazebo Harmonic with PX4 software-in-the-loop, 80.4% of the student-authored code the rover runs is shared, and 89.4% of the drone's. The abstraction adds under 1 ms of middleware latency. All 52 demonstration missions succeeded, and no safety violation occurred in more than 85 supervisory-control trials; an emergency stop takes effect in 285 ms on both vehicles. A YOLO11n detector trained only on automatically labelled simulator images reaches precision 0.944 and recall 0.979 on unseen worlds. The same value-aware planner collects more reward than a greedy baseline on both platforms: 87 against 71 points on the rover, and 84 against 63 on the drone. Under a CPU-only, Raspberry-Pi-class resource limit the detector becomes the bottleneck, while the safety layer is unaffected. All results are from simulation.

**Keywords:** embedded AI, ROS 2, PX4, software reuse, supervisory control, YOLO, orienteering, simulation.

## 1 Introduction

A ground rover and a quadrotor that must find objects, judge their value and visit the best ones need the same perception, mapping and decision logic. They move, sense and fail in very different ways, so in practice the application is written twice. Embedded AI adds a second constraint: the intelligence has to run on the vehicle's own small computer.

UARC places the intelligence in a shared core and puts everything vehicle-specific behind an adapter. Reconfiguration here means software portability through interfaces. It does not mean that a wheeled robot becomes a safe aircraft: the drone adapter talks to PX4, which keeps stabilisation and failsafes.

**Research question.** How much high-level software can be reused across a ground and an aerial platform, and what computational, latency and safety overhead does the abstraction introduce?

**Contributions.**

1. A layered ROS 2 architecture with platform-neutral interfaces, two vehicle adapters and a shared supervisory-control layer.
2. Shared AI modules: a detector trained without hand labels, a target mapper, and a value-aware mission planner that runs unchanged on both vehicles.
3. A reproducible evaluation against simulator ground truth on fixed, unseen world seeds, covering reuse, latency, safety, detection, localisation, planning and onboard-computer resource limits.

## 2 Related work

Three works each cover one layer UARC depends on; none addresses reusing AI logic across vehicle types.

| Work | Layer | What UARC takes from it | Limit for this study |
| --- | --- | --- | --- |
| Macenski et al., ROS 2 [1] | Middleware | Decoupled nodes, typed interfaces, per-stream quality of service | Reports adoption, not measured overhead |
| Meier et al., PX4 [2] | Flight-control firmware | High level sends setpoints and modes; firmware stabilises | Predates ROS 2 and the uXRCE-DDS bridge |
| Dobrokvashina et al., Gazebo modelling [3] | Simulation model | Method for links, sensors and controller plugins | ROS 1 and Gazebo Classic |

Because [1] gives no overhead numbers, UARC measures its own middleware latency. The setpoint boundary of [2] is adopted directly: an emergency stop on the drone requests a PX4-managed landing, not a motor cut in the air. Cross-embodiment robot learning trains one policy for many robots from large datasets. UARC is complementary: it reuses classical, inspectable modules through interfaces, which an embedded system can verify and run today.

## 3 Architecture

UARC separates what the robot should do (shared core) from how a given vehicle does it (adapter). No AI component can command a motor directly.

```mermaid
flowchart TB
  subgraph CORE["Shared AI core · platform-neutral /uarc interfaces"]
    direction LR
    P["Perception<br/>colour or YOLO11n"] --> M["Target mapper<br/>bearing + lidar range or altitude"] --> V["Value planner<br/>best order in budget"] --> MM["Mission manager<br/>explore, then collect"]
  end
  CORE --> SUP["Supervisory control<br/>E-STOP, local operator, remote operator, AI · 0.5 s watchdog"]
  SUP --> RA["Rover adapter<br/>differential drive, obstacle avoidance, SLAM pose"]
  SUP --> DA["Drone adapter<br/>PX4 offboard setpoints over uXRCE-DDS"]
  RA --> RS["Gazebo Harmonic: rover, 2D lidar, camera"]
  DA --> DS["PX4 v1.17 SITL + Gazebo: x500, camera"]
```

**Interfaces.** All shared modules use messages in the `/uarc/*` namespace: `RobotState`, `VehicleCapabilities`, `MotionGoal` (HOLD, GOTO, TAKEOFF, LAND, STOP) and `DetectionArray`. Positions are ENU metres everywhere; each adapter converts to its own frame, for example NED for PX4. A new vehicle joins by publishing its state and capabilities and accepting motion goals. No core code changes.

**Adapters.** The rover adapter turns goals into differential-drive velocity commands with obstacle-aware waypoint tracking. The drone adapter streams PX4 offboard position setpoints over uXRCE-DDS and maps LAND or E-STOP to PX4's own landing. Both check every goal against the vehicle's capabilities, for example refusing TAKEOFF on a rover.

**Supervisory control.** A mode manager arbitrates four modes (HOLD, MANUAL, AUTONOMOUS, E-STOP) by a fixed priority: E-STOP, then local operator, then remote operator, then AI. Mission goals reach the adapter only in AUTONOMOUS mode. If an operator's command stream stops for 0.5 s, the vehicle falls back to HOLD.

## 4 Shared AI pipeline

**Perception.** One node per camera runs a detector: a colour baseline, or YOLO11n fine-tuned from COCO weights. Training needs no hand labels. In simulation the pose of every object and of the camera is known, so each target's surface points are projected through a pinhole model to give its image box. Frames in which a target is cut by the image border or hidden behind an obstacle are skipped or masked. Three sets were produced this way: 1,358 rover images, 502 aerial images, and a 360° rig set.

**Target mapping.** Detections become world positions. The rover fuses each camera bearing with the 2D lidar range along that bearing. The drone has no lidar, so it intersects the pixel ray with the ground plane using its altitude. A target is published only after 15–20 observations from at least two viewpoints, which suppresses false positives. Two confirmed tracks at one place are one object, and the one seen more often is kept: within 0.4 m for different classes, within 0.7 m for the same class.

**Value-aware planning.** Each target carries a reward: cube 10, cylinder 20, sphere 50. Within a time budget the planner chooses which targets to visit and in what order. This is an orienteering problem, solved exactly by searching all visiting orders of up to seven targets; planning takes under 1 ms. A greedy nearest-first planner is the baseline.

**Mission.** The same node explores, plans and collects on both vehicles. The rover turns in place at survey points; the drone hovers over them. An adaptive mode, for the rover only, chooses survey points from the robot's own lidar map (free cells, 0.55 m clear of obstacles, at least 3 m from earlier views), drives up to unconfirmed sightings to check them, and re-plans when a target is confirmed while collecting.

## 5 Experimental setup

Every number is measured against Gazebo ground truth, never against what the robot believes. Each trial starts a fresh simulation, and world seeds are fixed and split so that no test world was seen in training.

| Item | Setting |
| --- | --- |
| Computer | Intel i7-13650HX, RTX 3050 6 GB; WSL2 with 32 GB and 12 CPUs |
| Software | Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic 8, PX4 v1.17 SITL, Ultralytics YOLO11n on PyTorch with CUDA |
| Arena | About 10 × 9 m, walls, grey box obstacles, red targets; randomised per seed |
| Vehicles | Differential-drive rover (camera, 2D lidar); PX4 x500 quadrotor (forward or downward camera) |
| Detection | Trained on seeds 1–10, tested on seeds 101–105 |
| Value missions | 10 unseen worlds (seeds 201–210) per planner; budget 150 s rover, 75 s drone |
| Reuse metric | Student-authored source lines of shared packages ÷ (shared + platform-specific); tests, launch files, models and third-party code excluded |
| Embedded profiles | Robot nodes confined by Linux cgroups: Jetson-class (6 cores, 200% CPU, 8 GB, GPU) and Pi-class (4 cores, 160% CPU, 4 GB, no GPU) |

## 6 Results

### 6.1 Software reuse

The drone shares 89.4% of the code it runs with the rover, and the rover shares 80.4% with the drone.

| Scope | Shared lines | Rover reuse | Drone reuse |
| --- | --- | --- | --- |
| Proposal scope (no supervisory layer) | 1,068 | 75.2% | 87.8% |
| With supervisory layer | 1,510 | 80.4% | 89.4% |

The AI extensions added 420 shared lines and no drone-specific line. Rover-specific code grew by 168 lines, for SLAM and lidar mapping. New intelligence went to the core; new sensors went to the adapters.

### 6.2 Latency and safety

The abstraction costs well under a millisecond, and safety decisions take effect within one control cycle.

| Measurement | Rover | Drone |
| --- | --- | --- |
| ROS 2 one-way latency, 64 B / 64 KB (median) | 0.57 / 0.62 ms | same middleware |
| E-STOP request → command at adapter (mean) | 5.6 ms | 2.8 ms |
| E-STOP request → stopped / landing started (mean, P95) | 285 ms, 398 ms | 285 ms, 330 ms |
| Operator override → vehicle responds (mean) | 86 ms | 1.07 s (PX4 braking) |
| Safety violations | 0 | 0 |

Through a network emulator, remote commands arrived after the added delay (56 ms at 50 ms, 206 ms at 200 ms), and the priority rules held with up to 30% packet loss. All 52 demonstration missions succeeded: 26 of 26 on each vehicle.

### 6.3 Perception and localisation

| Detector (unseen worlds) | Precision | Recall | Shape accuracy | Time per frame |
| --- | --- | --- | --- | --- |
| Colour baseline | 0.930 | 0.966 | no classes | 1.8 ms |
| YOLO11n, rover camera | 0.944 | 0.979 | 98.1% | 20 ms (GPU, 320 px) |

The aerial model reached mAP50 0.995 on held-out worlds. SLAM kept the rover within 8.3 cm of the truth on average (2.1% of distance travelled); wheel odometry drifted to 29 cm (10.2%). The drone's PX4 EKF2 estimate stayed within 6.7 cm.

### 6.4 Value-aware planning

The same planner beats the greedy baseline on both platforms, on the same ten unseen worlds. Rewards are means out of 112 available per world.

| Platform (budget) | Value-aware | Nearest-first | Win / loss / tie | Targets found | False targets | Location error |
| --- | --- | --- | --- | --- | --- | --- |
| Rover (150 s) | 87 | 71 | 5 / 1 / 4 | 3.8 of 4 | 0 | 14 cm |
| Drone (75 s) | 84 | 63 | 7 / 0 / 3 | 3.6 of 4 | 0 | 14 cm |

On the drone the budget leaves room for only two targets after exploring, so the choice of which two matters; the value-aware planner won 7 of the 10 worlds there and lost none. The drone mission reused the rover's mapper, planner and mission code unchanged.

In a first check of the adaptive mode (one random world, colour detector, SLAM, 180 s budget), the fixed procedure confirmed 1 of 3 targets. The adaptive procedure confirmed and collected 3 of 3 in 145 s with no false target. The adaptive mode was then benchmarked on the ten unseen worlds, with the same detector, planner and 150 s budget: it collected 106 of 112 points on average against 87 with the fixed survey points, found 4.0 of 4 targets, confirmed no false target, and did better in 7 worlds, worse in 1 and equal in 2 (one run per world).

### 6.5 Embedded resource profiles

| Measure | Desktop | Jetson-class | Pi-class | Pi-class, tuned |
| --- | --- | --- | --- | --- |
| YOLO time per frame, P50 | 27 ms | 27 ms | 190 ms | 177 ms |
| Image → detection, P50 | 48 ms | 48 ms | 760 ms | 236 ms |
| E-STOP P50, violations | 307 ms, 0 | 309 ms, 0 | 345 ms, 0 | 317 ms, 0 |
| Targets found (of 4, 3 worlds) | 4.0 | 3.7 | 1.7 | 2.0 |

Under the Pi-class limit, images queued while the CPU was busy, so each detection was about 0.8 s old and was placed at the wrong bearing on the turning rover. Processing only the newest frame and turning more slowly cut that latency threefold. Half the targets were still missed. The safety layer kept working in every profile, because it does not wait for the AI.

## 7 Discussion and limitations

**Answer to the research question.** Most of the high-level software can be shared: 80–89% of what each vehicle runs. The abstraction adds under 1 ms of middleware latency per message and 3–6 ms from a safety request to the adapter. The same AI behaviour gave comparable quality on both vehicles.

**Where the cost goes.** Sensor-specific perception is platform code by nature; the rover's SLAM and lidar mapping are its own. The second cost is compute: the AI workload, not the architecture, decides which onboard computer is enough.

**Safety is independent of AI load.** Arbitration sits below the AI and is lightweight, so E-STOP and override latencies stayed in the same range with the CPU at its limit. This matches the control boundary of PX4 [2].

**Limitations.**

- Everything runs in simulation: sensors are noise-free, and no claim is made about real flight safety or battery life.
- Targets are simple red shapes on a flat arena; precision on real objects would be lower.
- Value missions navigate on ground truth by default, which isolates perception and planning from localisation error.
- Samples are small: 10 worlds per planner and 3 per resource profile.
- The resource profiles approximate the boards with cgroup limits; they are not the boards.
- Exact search is limited to seven targets, and the adaptive benchmark is one run per world.

**Future work.** Receding-horizon replanning for larger target sets; hardware deployment, first the rover with a Jetson-class computer and then a Holybro X500 with a Pixhawk; and rover and drone working together, the drone exploring from above and the rover collecting.

## 8 Conclusion

A ground rover and a PX4 quadrotor can share one AI core: perception, target mapping, value-aware planning and supervisory control. Between 80% and 89% of the code each vehicle runs is common, and the abstraction adds under a millisecond of latency. The shared core completed every demonstration mission with no safety violation, and its planner outperformed a greedy baseline on both vehicles. Sensor-specific code stays on each platform, and the AI workload decides the onboard computer. The architectural lesson for embedded AI is to write the intelligence once and keep safety below it.

## References

[1] S. Macenski, T. Foote, B. Gerkey, C. Lalancette and W. Woodall, "Robot Operating System 2: Design, architecture, and uses in the wild," *Science Robotics*, vol. 7, no. 66, 2022. doi:10.1126/scirobotics.abm6074.

[2] L. Meier, D. Honegger and M. Pollefeys, "PX4: A node-based multithreaded open source robotics framework for deeply embedded platforms," in *Proc. IEEE ICRA*, 2015, pp. 6235–6240. doi:10.1109/ICRA.2015.7140074.

[3] A. Dobrokvashina, R. Lavrenov, Y. Bai, M. Svinin and E. Magid, "Efficient crawler robot modelling in Gazebo: A tutorial," in *Proc. WCSE 2022 Spring / 9th Int. Conf. on Industrial Engineering and Applications*, 2022, pp. 475–483. doi:10.18178/wcse.2022.04.056.

[4] S. Macenski and I. Jambrecic, "SLAM Toolbox: SLAM for the dynamic world," *Journal of Open Source Software*, vol. 6, no. 61, p. 2783, 2021.

[5] G. Jocher and J. Qiu, "Ultralytics YOLO11," software, Ultralytics, 2024.
