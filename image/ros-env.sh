# /etc/profile.d/ros-env.sh — ROS 2 for every login shell on the Romi.
# Installed by image/firstboot.sh.
if [ -f /opt/ros/kilted/setup.bash ] && [ -n "${BASH_VERSION:-}" ]; then
  . /opt/ros/kilted/setup.bash
  [ -f "$HOME/romi_ws/install/setup.bash" ] && . "$HOME/romi_ws/install/setup.bash"
fi
export ROS_DOMAIN_ID=42          # the garage ROS fleet's domain
export ROS_LOCALHOST_ONLY=0
