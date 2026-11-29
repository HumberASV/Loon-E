# shellcheck shell=sh
# Loon-E ROS environment for login shells (SSH, tmux). `start` sources this too.
# The domain keeps other ROS machines on the same Wi-Fi from seeing or driving the boat by
# accident (it is not security). The basestation must export the same value.
export ROS_DOMAIN_ID=42
[ -f /opt/ros/jazzy/setup.sh ] && . /opt/ros/jazzy/setup.sh
