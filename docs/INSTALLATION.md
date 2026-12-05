# UARC Installation (reproducible)

All steps were executed on the target laptop on 2026-11-17. The scripts are idempotent:
they detect existing installations and never remove anything.

## 0. Host prerequisites (Windows 11, PowerShell)
```powershell
wsl --version            # WSL >= 2.x, WSLg present
nvidia-smi               # Windows NVIDIA driver (WSL GPU support comes from it)
```
Do **not** install a Linux NVIDIA kernel driver inside WSL. `/usr/lib/wsl/lib/nvidia-smi`
is provided by the Windows driver.

## 1. WSL configuration — `%USERPROFILE%\.wslconfig`
```ini
[wsl2]
memory=32GB        # half of 64 GB, leaves room for Windows
processors=12      # of 20 logical CPUs
swap=16GB
guiApplications=true
```
Apply it with `wsl --shutdown`. Note that this stops every running distro, including Docker Desktop.

## 2. Ubuntu 24.04 distro (side by side with the existing 26.04 `Ubuntu`)
`wsl --install Ubuntu-24.04` hung on this machine, so the official image was imported directly:
```powershell
curl.exe -L -o ubuntu-24.04.5-wsl-amd64.wsl https://releases.ubuntu.com/noble/ubuntu-24.04.5-wsl-amd64.wsl
(Get-FileHash ubuntu-24.04.5-wsl-amd64.wsl).Hash   # must match releases.ubuntu.com/noble/SHA256SUMS
# expected: bb415d824822c4b878125729af451a5d18fb13d1cf5cbed9a7393ad64ac6039e
wsl --import Ubuntu-24.04 C:\Users\Yazan\WSL\Ubuntu-24.04 ubuntu-24.04.5-wsl-amd64.wsl --version 2
wsl -d Ubuntu-24.04 -u root -- bash setup/bootstrap_root.sh yazan   # user, systemd, TEMP sudo
wsl --terminate Ubuntu-24.04
```
`bootstrap_root.sh` grants **temporary** passwordless sudo, which the unattended install needs.
Remove it when you are done (step 7).

## 2b. Get the code (inside Ubuntu-24.04)
```bash
git clone https://github.com/yazankaakeh/rcwaa-tsr.git ~/uarc_ws
cd ~/uarc_ws/setup
```
`bootstrap_root.sh` (step 2) can be run from the clone:
`wsl -d Ubuntu-24.04 -u root -- bash /home/<user>/uarc_ws/setup/bootstrap_root.sh <user>`.

## 3. ROS 2 Jazzy
```bash
cd ~/uarc_ws/setup && ./install_ros2.sh
```
This adds the official `ros2-apt-source` package and installs `ros-jazzy-desktop`, `ros-dev-tools`,
`ros-jazzy-ros-gz`, ros2_control and ros2_controllers, xacro, robot/joint state publishers,
cv_bridge, colcon and rosdep.
Verify: `ros2 run demo_nodes_cpp talker` together with `ros2 run demo_nodes_py listener`.

## 4. Gazebo Harmonic
```bash
./install_gazebo.sh      # OSRF apt repo -> gz-harmonic (PX4 links against system gz libs)
gz sim --version         # 8.x
gz sim -s -r --iterations 2000 shapes.sdf   # headless stepping test
```

## 5. PX4 SITL + Micro XRCE-DDS Agent
```bash
./install_px4.sh   # clones PX4 v1.17.0, runs Tools/setup/ubuntu.sh --no-nuttx, make px4_sitl,
                   # builds Micro-XRCE-DDS-Agent v2.4.3 in ~/px4_ros_uxrce_dds_ws
```
Version rules: the Agent must be v2.x (PX4's client is v2.x, so v3.x will not work), and
`px4_msgs` must match the PX4 release (`release/1.17`).

## 6. UARC workspace
```bash
./setup_workspace.sh     # syncs sources to ~/uarc_ws, clones px4_msgs release/1.17, colcon build
./verify_environment.sh  # writes ~/uarc_ws/docs/VERIFICATION.md
```

## 7. Optional AI pipeline and security clean-up
```bash
./setup_ai.sh            # ~/uarc_ws/.venv (--system-site-packages), torch (CUDA if visible), ultralytics
passwd                   # set your Linux password
./finalize_security.sh   # removes /etc/sudoers.d/90-uarc-setup-temp
```
No model weights are downloaded automatically. To use YOLO, put a nano checkpoint (for example
`yolo11n.pt`, about 6 MB) in `~/uarc_ws/models/` and launch with `backend:=yolo`.
Ultralytics is AGPL-3.0 licensed; cite it and respect the licence in the report.

## Additional package for SLAM localisation

`localization:=slam` uses slam_toolbox. The scripts in `setup/` do not install it:
```bash
sudo apt install ros-jazzy-slam-toolbox
```
