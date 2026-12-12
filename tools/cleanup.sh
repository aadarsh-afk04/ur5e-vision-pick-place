#!/usr/bin/env bash
# Stop all simulation / ROS processes from earlier runs. Never kills shells or terminal windows.
self=$$; parent=$PPID
patterns=("ros2 launch" "gz sim" "ruby" "spawner" "move_group" "rviz2" "robot_state_publisher"
          "item_locator" "orchestrator" "parameter_bridge" "static_transform_publisher"
          "release_items" "topic echo" "ros_gz_sim" "controller_manager")
for pat in "${patterns[@]}"; do
  for pid in $(pgrep -f "$pat"); do
    if [ "$pid" = "$self" ] || [ "$pid" = "$parent" ]; then continue; fi
    comm=$(ps -o comm= -p "$pid" 2>/dev/null)
    case "$comm" in
      zsh|bash|sh|dash|fish|tmux*|screen|gnome-terminal*|kgx|ptyxis*|konsole|xterm|code|claude*|electron*) continue ;;
    esac
    kill -9 "$pid" 2>/dev/null
  done
done
rm -f /tmp/ros2-control-controller-spawner.lock
ros2 daemon stop >/dev/null 2>&1
echo "cleanup done"
