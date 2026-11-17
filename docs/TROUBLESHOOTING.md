# Troubleshooting (Windows 11 / WSL2 / Gazebo / PX4)

| Symptom | Cause / fix |
|---|---|
| `wsl --install Ubuntu-24.04` hangs with no output | Seen on this machine. Import the official image instead (INSTALLATION.md §2). |
| Wrong Ubuntu version | The distro named `Ubuntu` is 26.04 here. Always use `wsl -d Ubuntu-24.04`. |
| `.wslconfig` change has no effect | Run `wsl --shutdown`, then reopen. Check with `nproc` and `free -g`. |
| `nvidia-smi` missing in WSL | Update the **Windows** NVIDIA driver. Never `apt install nvidia-driver-*` inside WSL. |
| Gazebo GUI black, crashes, or very slow | Try `export LIBGL_ALWAYS_SOFTWARE=0`. Check `glxinfo -B` (mesa-utils) shows D3D12 (NVIDIA). Run headless (`-s`, `headless:=true`) for measurements. Use `--render-engine ogre` if ogre2 fails. |
| `gpu_lidar` publishes nothing when headless | Rendering sensors still need EGL/GL. Check `gz sim -s` logs for render engine errors. If needed run `export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA`. |
| No `/scan` or `/odom` in ROS | The bridge is not running, or the topic names differ. Check `gz topic -l` against `ros2 topic list`. |
| Rover does not move | Make sure `/clock` is bridged (nodes use sim time). `ros2 topic echo /cmd_vel`. Check the `/uarc/robot_state` detail field. |
| No `/fmu/*` topics | MicroXRCEAgent is not running or is on the wrong port (8888/UDP). Check the PX4 log for `uxrce_dds_client`. Agent must be v2.4.3, not v3. |
| `/fmu/out/vehicle_status` missing but `_v1` exists | Normal for PX4 ≥ 1.16 (message versioning). The adapter subscribes to both. |
| px4_msgs type errors / no messages received | px4_msgs branch must match PX4 (`release/1.17` for v1.17.0). Rebuild the workspace. |
| PX4 refuses to arm | Look at `commander status` / `preflight` in pxh. Wait for EKF to converge (~10 s after start). |
| Offboard rejected | Setpoints must stream before switching. The adapter sends 20 (~1 s) first. Don't stop the adapter mid-flight. |
| Two ROS graphs interfere | Set `export ROS_DOMAIN_ID=<n>` per experiment, or `ROS_LOCALHOST_ONLY=1`. |
| Slow builds | The project lives in `~/` (ext4), **not** `/mnt/c`. Keep it there. |
| `pip install` error "externally-managed-environment" | Use the UARC venv (`~/uarc_ws/.venv`). Never install with pip into system Python. |
| CUDA not available in torch | Check `nvidia-smi` in WSL. Reinstall the cu128 wheel via `setup_ai.sh`. The CPU fallback works automatically. |
| Docker Desktop stopped | `wsl --shutdown` stops it. Restart Docker Desktop. |
| PX4 log grows to GBs of `pxh>` | PX4 started with stdin=/dev/null. Use `run_drone_sim.sh`, which feeds a FIFO. Send shell commands with `echo "commander status" > ~/uarc_ws/log/px4_shell.fifo` |
| `Preflight Fail: No connection to the GCS` | Headless SITL without QGroundControl. `run_drone_sim.sh` sets `NAV_DLL_ACT 0` (simulation only), or connect QGroundControl |
| `numpy.core.multiarray failed to import` (cv2/cv_bridge) | PX4's `ubuntu.sh` put numpy 2.x in `~/.local`. `pip install --user --break-system-packages "numpy<2" "pandas<2.3"` |
| PX4 build: `Cannot find source file heatshrink/...` | Empty submodule work tree. `git submodule foreach --recursive 'git reset --hard HEAD'` (automated in `install_px4.sh`) |
| Gazebo uses lots of CPU, GPU idle | WSL Mesa falls back to llvmpipe. `GALLIUM_DRIVER=d3d12 MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` moves rendering to the RTX 3050 but lowers the camera rate in WSL. Benchmark both |
