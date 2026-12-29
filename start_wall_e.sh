#!/bin/bash
# Starts WALL-E's map, camera and driving page in the background; it keeps running after you log out.
# Stop it with: pkill -INT -f '[w]all_e.launch.py'
launcher='^[^ ]*python3 [^ ]*ros2 launch [^ ]*wall_e\.launch\.py'
running() { pgrep -f "$launcher|^[^ ]*python3 [^ ]*wall_e\.py|^[^ ]*(async_slam_toolbox_node|rplidar_composition)" > /dev/null; }
# After a stop, SLAM can need half a minute to go away.
for _ in $(seq 40); do running && ! pgrep -f "$launcher" > /dev/null || break; sleep 1; done
if running; then
  echo "Already running. Stop it first with: pkill -INT -f '[w]all_e.launch.py'"; exit 1
fi
source /opt/ros/jazzy/setup.bash
umask 077  # the log holds the page's PIN
log=~/wall_e/run_$(date +%F_%H%M%S).log
# A background program ignores Ctrl+C signals unless they are switched on again.
setsid python3 -c 'import os, signal, sys
signal.signal(signal.SIGINT, signal.SIG_DFL)
os.execvp(sys.argv[1], sys.argv[1:])' ros2 launch ~/wall_e/wall_e.launch.py > "$log" 2>&1 < /dev/null &
echo "Started. Log: $log"
