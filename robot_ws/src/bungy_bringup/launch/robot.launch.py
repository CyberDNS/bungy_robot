"""Full bringup of the Bungy robot (runs on the Raspberry Pi).

Starts robot_state_publisher, ros2_control (Dynamixel drive), the cmd_vel relay,
RPLIDAR, BNO055 IMU, the EKF, the ToF floor sensors, the bumpers, the safety filter and
(optionally) the joystick teleop and the AI camera.

Command path: twist_mux -> /cmd_vel -> safety_filter -> /cmd_vel_safe -> relay -> diff_cont.

Arguments:
  joystick:=true|false      include joystick teleop (default true)
  camera:=true|false        Raspberry Pi AI Camera: JPEG image + on-sensor detections (default true)
  camera_model:=<rpk>       IMX500 network ('' = image only, default SSD MobileNetV2 object detection)
  camera_rotation:=<deg>    0/90/180/270 clockwise, for the camera mounting (default 0)
  dynamixel_port:=<device>  serial device of the Dynamixel USB adapter
  lidar_port:=<device>      serial device of the RPLIDAR
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# Qwiic chain (BNO055 0x28, INA219 0x40) on I2C6: SDA pin 15 / GPIO22, SCL pin 16 / GPIO23.
# Pins 1-12 are covered by the Argon Mini Fan, so I2C1 (pins 3/5) is no longer used.
I2C_BUS = 6


def generate_launch_description():
    joystick = LaunchConfiguration("joystick")
    dynamixel_port = LaunchConfiguration("dynamixel_port")
    lidar_port = LaunchConfiguration("lidar_port")
    camera = LaunchConfiguration("camera")

    arguments = [
        DeclareLaunchArgument(
            "joystick", default_value="true",
            description="Include joystick teleop (joy + teleop_twist_joy)",
        ),
        DeclareLaunchArgument(
            "dynamixel_port",
            default_value="/dev/serial/by-id/usb-FTDI_USB__-__Serial_Converter_FT78LS5T-if00-port0",
            description="Serial device of the Dynamixel USB adapter",
        ),
        DeclareLaunchArgument(
            "camera", default_value="true",
            description="Start the AI camera node (image + on-sensor object detection)",
        ),
        DeclareLaunchArgument(
            "camera_model",
            default_value="/usr/share/imx500-models/imx500_network_ssd_mobilenetv2_fpnlite_320x320_pp.rpk",
            description="IMX500 network (.rpk); empty = image only",
        ),
        DeclareLaunchArgument(
            "camera_rotation", default_value="0",
            description="Camera image rotation in degrees clockwise (0/90/180/270)",
        ),
        DeclareLaunchArgument(
            "lidar_port",
            default_value="/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0",
            description="Serial device of the RPLIDAR",
        ),
    ]

    # Robot description from core_ws (bungy_description)
    urdf_path = PathJoinSubstitution([
        FindPackageShare("bungy_description"), "urdf", "bungy_robot.urdf.xacro"
    ])
    robot_description = ParameterValue(
        Command(["xacro", " ", urdf_path, " use_ros2_control:=true",
                 " dynamixel_port:=", dynamixel_port]),
        value_type=str,
    )

    controllers_yaml = PathJoinSubstitution([
        FindPackageShare("bungy_bringup"), "config", "controllers.yaml"
    ])
    ekf_config = PathJoinSubstitution([
        FindPackageShare("bungy_bringup"), "config", "ekf.yaml"
    ])

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        namespace="bungy",
        parameters=[{"robot_description": robot_description, "frame_prefix": "bungy/"}],
        remappings=[("joint_states", "/bungy/joint_states")],
        output="screen",
    )

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        name="controller_manager",
        namespace="bungy",
        parameters=[controllers_yaml],
        output="screen",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        # ros2_control 6 (Lyrical) no longer hands the controller_manager's parameters to the
        # controllers: each spawner loads the controller's section of the file itself
        arguments=["joint_state_broadcaster", "--controller-manager", "/bungy/controller_manager",
                   "--param-file", controllers_yaml],
        output="screen",
    )

    diff_drive_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_cont", "--controller-manager", "/bungy/controller_manager",
                   "--param-file", controllers_yaml],
        output="screen",
    )

    # All velocity sources (joystick, Nav2, test scripts) go through twist_mux, which publishes
    # /cmd_vel. Locks: /pause_navigation blocks the autonomous inputs, /e_stop blocks all.
    twist_mux = Node(
        package="twist_mux",
        executable="twist_mux",
        name="twist_mux",
        output="screen",
        parameters=[PathJoinSubstitution([FindPackageShare("bungy_bringup"), "config", "twist_mux.yaml"])],
        remappings=[("cmd_vel_out", "/cmd_vel")],
    )

    # B pauses autonomous driving (joystick still works), Menu resumes it
    pause_button = Node(
        package="bungy_bringup",
        executable="pause_node",
        name="pause",
        output="screen",
    )

    # battery voltage / current from the INA219 -> /bungy/battery
    battery = Node(
        package="bungy_bringup",
        executable="battery_node",
        name="battery",
        output="screen",
        parameters=[{"i2c_bus": I2C_BUS}],
    )

    # ToF floor sensors (VL53L4CD behind the TCA9548A mux) -> /bungy/tof/<position> (Range)
    tof = Node(
        package="bungy_bringup",
        executable="tof_node",
        name="tof",
        output="screen",
        parameters=[{"i2c_bus": I2C_BUS}],
    )

    # bumper microswitches -> /bungy/bumper/<position> (Bool)
    bumper = Node(
        package="bungy_bringup",
        executable="bumper_node",
        name="bumper",
        output="screen",
    )

    # /cmd_vel -> /cmd_vel_safe: no linear motion towards a bumper hit, drop-off or low obstacle
    safety_filter = Node(
        package="bungy_bringup",
        executable="safety_filter",
        name="safety_filter",
        output="screen",
    )

    # /cmd_vel_safe (Twist) -> /bungy/diff_cont/cmd_vel (TwistStamped)
    twist_relay = Node(
        package="bungy_bringup",
        executable="twist_to_stamped_relay",
        name="twist_to_stamped_relay",
        output="screen",
        parameters=[
            {"input_topic": "/cmd_vel_safe"},
            {"output_topic": "/bungy/diff_cont/cmd_vel"},
            {"frame_id": "bungy/base_link"},
        ],
    )

    lidar_node = Node(
        package="rplidar_ros",
        executable="rplidar_composition",
        name="rplidar_node",
        output="screen",
        parameters=[{
            "serial_port": lidar_port,
            "serial_baudrate": 115200,  # RPLIDAR A1; the rplidar_ros source default (1000000) is for S/A3 models
            "frame_id": "bungy/laser_link",
            "angle_compensate": True,
            "scan_frequency": 7.0,
        }],
    )

    imu_node = Node(
        package="bno055",
        executable="bno055",
        name="bno055_imu",
        output="screen",
        parameters=[{
            "connection_type": "i2c",
            "i2c_bus": I2C_BUS,
            "i2c_addr": 40,
            "frame_id": "bungy/imu_link",
            "data_query_frequency": 10,
            "calib_status_frequency": 0.1,
            "operation_mode": 8,  # IMU mode (gyro + accel only, no magnetometer)
        }],
    )

    # EKF: wheel odometry + IMU yaw -> odom->base_link TF
    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        namespace="bungy",
        output="screen",
        parameters=[ekf_config],
        remappings=[("odometry/filtered", "/bungy/odometry/filtered")],
    )

    # Raspberry Pi AI Camera: one node owns the camera, the network runs on the IMX500 sensor
    camera_node = Node(
        package="bungy_bringup",
        executable="camera_node",
        name="camera",
        namespace="bungy",
        output="screen",
        parameters=[{
            "model": LaunchConfiguration("camera_model"),
            "rotation": ParameterValue(LaunchConfiguration("camera_rotation"), value_type=int),
        }],
        condition=IfCondition(camera),
    )

    joystick_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare("bungy_bringup"), "launch", "joystick.launch.py"])
        ]),
        condition=IfCondition(joystick),
    )

    return LaunchDescription(arguments + [
        robot_state_publisher,
        controller_manager,
        joint_state_broadcaster_spawner,
        diff_drive_controller_spawner,
        twist_mux,
        pause_button,
        battery,
        tof,
        bumper,
        safety_filter,
        twist_relay,
        lidar_node,
        imu_node,
        ekf_node,
        camera_node,
        joystick_launch,
    ])
