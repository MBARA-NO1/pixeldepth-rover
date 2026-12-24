#!/bin/bash
# phone_bridge + rover_localization (mode:=phone) as systemd user units, which outlive the terminal
WS=${PIXELDEPTH_WS:-$HOME/pixeldepth-rover-v011-test/pi/ros2_ws}
run() { systemd-run --user --quiet --collect --unit="$1" -p KillSignal=SIGINT -p KillMode=mixed -p TimeoutStopSec=20 \
  bash -c "source /opt/ros/jazzy/setup.bash; source $WS/install/setup.bash; export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}; exec $2"; }
case "$1" in
  start) systemctl --user is-active -q pixeldepth-loc && { echo "already running"; exit 0; }
         run pixeldepth-bridge "ros2 launch phone_bridge phone_bridge.launch.py"
         run pixeldepth-loc "ros2 launch rover_localization localization.launch.py mode:=phone" ;;
  stop) systemctl --user stop pixeldepth-monitor pixeldepth-localizer pixeldepth-loc pixeldepth-bridge 2>/dev/null ;;
  status) systemctl --user is-active pixeldepth-bridge pixeldepth-loc ;;
  log) journalctl --user -u pixeldepth-bridge -u pixeldepth-loc -u pixeldepth-localizer -u pixeldepth-monitor -n "${2:-30}" --no-pager -o cat ;;
  # restart one node only; a running recording (geo_mapper) goes on
  localizer|monitor) systemctl --user stop pixeldepth-$1 2>/dev/null; pkill -INT -f "$WS/install/rover_localization/lib/rover_localization/$1 "; sleep 3
         run pixeldepth-$1 "ros2 run rover_localization $1 --ros-args -r __node:=$1 --params-file $WS/install/rover_localization/share/rover_localization/config/localization.yaml" ;;
  *) echo "usage: $0 start|stop|localizer|monitor|status|log [lines]" ;;
esac
