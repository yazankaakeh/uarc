# UARC environment verification

Generated: 2026-11-17T22:11:28+03:00

| Check | Result | Evidence |
|---|---|---|
| Ubuntu 24.04 | PASS | Ubuntu 24.04.5 LTS |
| WSL2 kernel | PASS | 6.18.58.1-microsoft-standard-WSL2 |
| GPU visible (WSL driver) | PASS | NVIDIA GeForce RTX 3050 6GB Laptop GPU, 6144 MiB, 581.86 |
| No Linux NVIDIA kernel driver installed | PASS | none |
| WSLg display | PASS | DISPLAY=:0 WAYLAND=wayland-0 |
| Internet | PASS |  |
| ROS 2 distro | PASS | Version: 0.11.0-1noble.20261105.164848 |
| ROS 2 talker/listener | PASS | [INFO] [1794942670.888776084] [talker]: Publishing: "Hello World: 0" [INFO] [1794942671.873517273] [talker]: Publishing: "Hello World: 1" [INFO] [1794942672.873538656] [talker]: Publishing: "Hello World: 2" [INFO] [1794942673.895233496] [talker]: Publishing: "Hello World: 3" [INFO] [1794942674.882137795] [talker]: Publishing: "Hello World: 4" [INFO] [1794942670.889496905] [listener]: I heard: [Hello World: 0] |
| Gazebo Harmonic | PASS | Gazebo Sim, version 8.15.0 |
| Gazebo headless stepping | PASS | 2000 iterations ok |
| ros_gz_bridge installed | PASS | /opt/ros/jazzy |
| PX4 v1.17.0 SITL binary | PASS | v1.17.0 |
| MicroXRCEAgent | PASS | /home/yazan/px4_ros_uxrce_dds_ws/install/microxrcedds_agent/bin/MicroXRCEAgent |
| UARC packages built | PASS | uarc_benchmarks uarc_bringup uarc_core uarc_drone uarc_hardware uarc_interfaces uarc_navigation uarc_perception uarc_rover uarc_simulation  |
| px4_msgs built | PASS | # Encodes the system state of the vehicle published by commander Traceback (most recent call last):   File "/opt/ros/jazzy/bin/ros2", line 33, in <module>     sys.exit(load_entry_point('ros2cli==0.32.14', 'console_scripts', 'ros2')())              ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^   File "/opt/ros/jazzy/lib/python3.12/site-packages/ros2cli/cli.py", line 91, in main     rc = extension.main(parser=parser, args=args)          ^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^   File "/opt/ros/jazzy/lib/python3.12/site-packages/ros2interface/command/interface.py", line 35, in main     return extension.main(args=args)            ^^^^^^^^^^^^^^^^^^^^^^^^^   File "/opt/ros/jazzy/lib/python3.12/site-packages/ros2interface/verb/show.py", line 219, in main     _show_interface(   File "/opt/ros/jazzy/lib/python3.12/site-packages/ros2interface/verb/show.py", line 168, in _show_interface     _print_interface_line(   File "/opt/ros/jazzy/lib/python3.12/site-packages/ros2interface/verb/show.py", line 155, in _print_interface_line     print(f'{indent_string}{text}') BrokenPipeError: [Errno 32] Broken pipe Exception ignored in: <_io.TextIOWrapper name='<stdout>' mode='w' encoding='utf-8'> BrokenPipeError: [Errno 32] Broken pipe |

Simulation-level tests (rover motion, PX4 takeoff/land) are recorded separately in SETUP_LOG.md.
