#!/bin/bash
# On the Pi: stop a running robot launch safely.
#   tools/stop_robot.sh            e-stop, then shut the launch down (SIGINT, SIGTERM after 30 s)
#   tools/stop_robot.sh --estop    only the e-stop (blocks every input incl. the joystick; the
#                                  launch keeps running; release: ros2 topic pub --once /e_stop ...false)
# The e-stop is published for 2 s so twist_mux surely receives it (a bare `ros2 topic pub --once`
# can exit before discovery has finished, and then nothing arrives).
cd "$(dirname "$0")/../robot_ws" || exit 1
source ./setup.bash >/dev/null 2>&1

echo "e-stop"
timeout 3 ros2 topic pub -r 5 --qos-durability transient_local --qos-reliability reliable \
    /e_stop std_msgs/msg/Bool "{data: true}" >/dev/null 2>&1
[ "$1" = "--estop" ] && exit 0

pids=$(pgrep -f '^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch bungy_')
if [ -z "$pids" ]; then echo "no robot launch running"; exit 0; fi
echo "stopping launch ($pids)"
kill -INT $pids
for _ in $(seq 30); do
    pgrep -f '/opt/ros/jazzy/|robot_ws/install/' >/dev/null || { echo "stopped"; exit 0; }
    sleep 1
done
echo "still running after 30 s: SIGTERM"
pkill -TERM -f '/opt/ros/jazzy/lib/|robot_ws/install/'
sleep 5
pkill -KILL -f '/opt/ros/jazzy/lib/|robot_ws/install/'
kill -KILL $pids 2>/dev/null   # the launch process itself
pgrep -af '/opt/ros/jazzy/|robot_ws/install/' || echo "stopped"
