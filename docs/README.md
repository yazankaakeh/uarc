# UARC documentation

Everything about the project in one place. UARC (Universal AI Robotic Controller) is the ARI5007 Embedded AI term project at Bahçeşehir University (BAU), Fall 2026–2027: one AI core that drives both a ground rover and a PX4 quadrotor in simulation.

## Start here

| Document | What it is |
| --- | --- |
| [RUN_GUIDE.md](RUN_GUIDE.md) | How to start and operate the system: Control Center, simulation options, value missions, control modes, commands, common problems |
| [PAPER.md](PAPER.md) | Research paper: architecture, method, results, limitations, references |
| [UARC_Presentation_BAU.pptx](UARC_Presentation_BAU.pptx) | 12-slide presentation |
| [UARC_Poster_BAU.pdf](UARC_Poster_BAU.pdf) | A3 research poster |

## Reference

| Document | What it is |
| --- | --- |
| [INSTALLATION.md](INSTALLATION.md) | Installing the environment on Windows 11 + WSL2, script by script |
| [ARCHITECTURE.md](ARCHITECTURE.md) | Packages, interfaces and design decisions |
| [SIMULATION.md](SIMULATION.md) | Launch commands and manual checks for the rover and the drone |
| [EXPERIMENTS.md](EXPERIMENTS.md) | How each measurement is taken |
| [VERIFICATION.md](VERIFICATION.md) | Environment and test verification |
| [TROUBLESHOOTING.md](TROUBLESHOOTING.md) | Problems on Windows, WSL2, Gazebo and PX4 |
| [SETUP_LOG.md](SETUP_LOG.md) | Log of the setup and of the bugs found and fixed |

## Key results (simulation)

| Result | Value |
| --- | --- |
| Code shared between the vehicles | 80.4% of what the rover runs, 89.4% of what the drone runs |
| Middleware latency added | under 1 ms (median 0.57 ms) |
| E-STOP to rover stopped / drone landing started | 285 ms mean |
| Safety violations in 85+ control trials | 0 |
| Demonstration missions | 52 of 52 completed |
| YOLO11n on unseen worlds | precision 0.944, recall 0.979, shape accuracy 98.1% |
| Value-aware vs nearest-first planner (of 112 points) | rover 85 vs 72, drone 80 vs 57 |

The numbers come from `results/` and are explained in [PAPER.md](PAPER.md). All of them are simulation results (Gazebo Harmonic + PX4 v1.17 SITL).
