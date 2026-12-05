#!/bin/bash
# On the Pi: start robot.launch.py in the background, detached from the shell, with a log file.
#   tools/start_robot.sh [launch args]   e.g. tools/start_robot.sh joystick:=false
# A running launch is stopped first (tools/stop_robot.sh). The log goes to ~/robot_logs/ (not /tmp, so it
# survives a reset), ~/robot_logs/latest.log points to the newest one. Waits until diff_cont is
# active (or failed) and prints the result. This makes the robot drivable: run it only when that is OK.
TOOLS="$(cd "$(dirname "$0")" && pwd)"
cd "$TOOLS/../robot_ws" || exit 1

pgrep -f '^/usr/bin/python3 /opt/ros/lyrical/bin/ros2 launch bungy_' >/dev/null && "$TOOLS/stop_robot.sh"

mkdir -p ~/robot_logs
log=~/robot_logs/robot-$(date +%Y%m%d-%H%M%S).log
ln -sf "$log" ~/robot_logs/latest.log
setsid nohup bash -c 'source ./setup.bash && exec ros2 launch bungy_bringup robot.launch.py "$@"' \
    _ "$@" > "$log" 2>&1 < /dev/null &
echo "launch started, log: $log"

for _ in $(seq 60); do
    grep -q -E 'spawner_diff_cont\].*(activated|Failed)|spawner-[0-9]+\].*died' "$log" && break
    sleep 2
done
if grep -q 'Configured and activated diff_cont' "$log"; then
    echo "robot ready (diff_cont active)"
else
    echo "robot NOT ready, errors:"
    grep -E 'ERROR|FATAL|died' "$log" | head -10
    exit 1
fi
