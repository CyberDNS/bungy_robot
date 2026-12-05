"""Autonomous exploration: robot + slam_toolbox + Nav2 + the frontier explorer.

  ros2 launch bungy_bringup exploration.launch.py
  ros2 launch bungy_bringup exploration.launch.py robot:=false   # on the VM, robot.launch.py runs on the Pi

The robot maps the house by itself and comes back to where it started. Start it in an open spot;
no initial pose or saved map is needed. Watch it in rviz on the NUC (tools/rviz_nav.sh).

The joystick is the safety override, as everywhere (twist_mux):
  - move the stick: you drive, the explorer cancels its goal and resumes 3 s after you let go
  - B: pause (the robot stops, the stick still works), Menu: resume
  - /e_stop: blocks everything, including the stick
Drop-offs stop the wheels in the safety filter; the explorer then marks the spot and backs off.

Save the map when it says "exploration finished": tools/save_map.sh NAME.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup = FindPackageShare("bungy_bringup")

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([bringup, "launch", "navigation.launch.py"])),
        launch_arguments={"slam": "true", "robot": LaunchConfiguration("robot")}.items(),
    )

    explorer = Node(package="bungy_bringup", executable="explorer", name="explorer", output="screen")

    robot_arg = DeclareLaunchArgument("robot", default_value="true",
                                      description="Also start the robot bringup (robot.launch.py); false on the VM")

    return LaunchDescription([robot_arg, navigation, explorer])
