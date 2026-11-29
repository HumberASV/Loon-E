# Loon-E
[![Loone Tests](https://github.com/HumberASV/Loon-E/actions/workflows/tests.yml/badge.svg)](https://github.com/HumberASV/Loon-E/actions/workflows/tests.yml)

[Humber ASV](https://humberasv.ca/)'s Autonomous Surface Vehicle (ASV) project: Loon-E.
The boat's public colcon package, containing the code for the boat's various systems, including control, mapping, planning, and communication.

# Technology

| Technology | Version | Purpose |
|------------|---------|---------|
| JetPack / L4T | 7.2 / 39.2.2 | NVIDIA's OS image for the Jetson Orin Nano Super. |
| Ubuntu Noble | 24.04 | Operating system for development and deployment. |
| ROS 2 Jazzy Jalisco | LTS, EOL May 2029 | Robotics middleware for communication between different components of the system. |
| ZED SDK | 5.6.0 | Software Development Kit for the ZED stereo camera, used for vision processing. |
| ZED ROS 2 wrapper | 5.6.0 | `src/zedx`, unmodified Stereolabs release. The boat's camera settings are in `src/loone/config/zed_overrides.yaml`. |

The boat itself (packages, services, network, camera driver, boot entry) is set up by
[`system/install.sh`](system/README.md), which also shows any drift from the repo with `--diff`.

## Building

On the boat, run [`system/install.sh`](system/README.md) first. Elsewhere, install
[ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) on Ubuntu 24.04.

```bash
git clone --recurse-submodules https://github.com/HumberASV/Loon-E ~/Loon-E && cd ~/Loon-E
source /opt/ros/jazzy/setup.bash
rosdep update && rosdep install --from-paths src --ignore-src -y --skip-keys topic_based_ros2_control
pip install --user --break-system-packages -r requirements.txt   # hardware libraries rosdep can't install
colcon build --symlink-install --parallel-workers 2              # never with sudo
```

`zed_wrapper` needs the ZED SDK and CUDA. Without them (a laptop), add `--packages-skip-regex '^zed'`.

`topic_based_ros2_control` (a dependency of the URDF submodule) has no Jazzy release; on Jazzy it became
[`topic_based_hardware_interfaces`](https://github.com/ros-controls/topic_based_hardware_interfaces).
The boat runs no controller_manager, so only `robot_state_publisher` reads the URDF and the key is skipped.

Tests: `colcon test --packages-select loone`, or the pytest command in `.github/workflows/tests.yml`.

## Running the boat

```bash
start                              # terminal 1: the whole stack (start slam_launch.py = camera + SLAM only)
ros2 run loone terminal_node       # terminal 2: drive by typing commands
```

`start` runs inside the tmux session `loone` (reattach: `tmux attach -t loone`), so the stack
survives a Wi-Fi drop. Run `terminal_node` in a plain SSH session, never in tmux: the boat's sshd
ends a session that goes silent for ~6 s, which kills `terminal_node`, and `hardware_node`
then stops the props. If the stack exits, its log is in `~/.ros/log/latest/launch.log`.

`ROS_DOMAIN_ID` is 42 (set in `/etc/profile.d/loone.sh`). Any machine that talks to the boat needs the same value.

## Project Structure

```text
Loon-E/
├── .github/workflows/           # CI (Loone Tests)
├── build/                       # Colcon intermediate files (not tracked)
├── install/                     # Colcon package installation (not tracked)
├── log/                         # Colcon logging information (not tracked)
├── src/                         # Source packages
│   ├── loone/                   # Main boat package (ament_python)
│   │   ├── config/              # Node parameters (config.yaml), ZED overrides, SLAM / navsat / nav2 configs
│   │   ├── launch/              # Launch files
│   │   ├── loone/               # Python nodes
│   │   │   ├── hardware/        # HardwareController + propellor, ball launcher and battery controllers (gps.py is a shell)
│   │   │   ├── hardware_node.py # ROS interface to the hardware
│   │   │   ├── demo.py          # One-shot hardware demo (hardware_test)
│   │   │   ├── task.py          # Task logic (shell, not implemented yet)
│   │   │   └── terminal_node.py # Relays commands typed in a terminal to hardware_node
│   │   ├── model/               # ONNX model
│   │   ├── rviz/                # RViz config
│   │   └── test/                # pytest suite
│   ├── loone_interfaces/        # Custom messages (Phone, Task)
│   ├── loone_urdf/              # Robot description, package le1000_urdf_t4 (submodule)
│   └── zedx/                    # ZED camera ROS 2 wrapper (submodule, stereolabs/zed-ros2-wrapper v5.6.0)
├── system/                      # Boat OS configuration: installer, files, package lists (see system/README.md)
├── tools/                       # Scripts for hardware management, calibration and diagnostics
├── wiki/                        # Additional documentation
│   ├── CAMERA.md                # Debugging the ZED X camera
│   ├── CONTRIBUTING.md          # Instructions on contributing to this repository
│   ├── PWM.md                   # Debugging the PWM hardware (ESCs, servos)
│   └── TODO.md                  # Outstanding work (e.g. replacing the phone GPS source)
├── requirements.txt             # Python dependencies
├── LICENSE                      # MIT license
└── README.md                    # Primary documentation
```

## Contributing

See the [contribution guide](wiki/CONTRIBUTING.md) to see how you can contribute!

## fast build
colcon build --symlink-install --packages-skip zed_debug
