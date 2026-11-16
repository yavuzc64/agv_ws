"""Manual driving over UDP: roboteq_driver + udp_teleop (+ PLC light), one set of speed arguments.

The speed limits live here so that driver and teleop can never disagree: the driver's motor
and velocity caps are derived from the top (boost) speed and the robot geometry in roboteq.yaml.

    ros2 launch bringup manual_drive.launch.py
    ros2 launch bringup manual_drive.launch.py normal_speed:=0.2 boost_factor:=2.0
    ros2 launch bringup manual_drive.launch.py gamepad:=true     # gamepad on the robot PC
    ros2 launch bringup manual_drive.launch.py plc:=false        # without the PLC light
    ros2 launch bringup manual_drive.launch.py mux:=true         # teleop -> /cmd_vel_teleop, twist_mux -> /cmd_vel

With mux:=true the autonomous chain enters the mux on /cmd_vel_auto (agv_collision_monitor output).
The gamepad wins while the drive is armed; udp_teleop stops publishing when disarmed, so autonomy takes over.
"""
import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    roboteq_params = LaunchConfiguration("roboteq_params").perform(context)
    teleop_params = LaunchConfiguration("teleop_params").perform(context)
    gamepad = LaunchConfiguration("gamepad").perform(context).lower() in ("true", "1")
    gamepad_params = LaunchConfiguration("gamepad_params").perform(context)
    normal = float(LaunchConfiguration("normal_speed").perform(context))
    boost = float(LaunchConfiguration("boost_factor").perform(context))
    lin_accel = float(LaunchConfiguration("linear_accel").perform(context))
    lin_decel = float(LaunchConfiguration("linear_decel").perform(context))
    ang_accel = float(LaunchConfiguration("angular_accel").perform(context))
    ang_decel = float(LaunchConfiguration("angular_decel").perform(context))
    odom_tf = LaunchConfiguration("odom_tf").perform(context).lower() in ("true", "1")
    plc = LaunchConfiguration("plc").perform(context).lower() in ("true", "1")
    plc_params = LaunchConfiguration("plc_params").perform(context)
    mux = LaunchConfiguration("mux").perform(context).lower() in ("true", "1")
    mux_params = LaunchConfiguration("twist_mux_params").perform(context)

    with open(roboteq_params) as f:
        geom = yaml.safe_load(f)["roboteq_driver"]["ros__parameters"]
    gear = float(geom["gear_ratio"])
    # wheel_radius and track_width have one source: description/config/robot.yaml.
    robot_file = os.path.join(get_package_share_directory("description"), "config", "robot.yaml")
    with open(robot_file) as f:
        robot_geometry = yaml.safe_load(f)["geometry"]
    radius = float(robot_geometry["wheel_radius"])
    track = float(robot_geometry["track_width"])

    if normal <= 0 or boost < 1.0:
        raise RuntimeError("normal_speed must be > 0 and boost_factor >= 1")
    top = normal * boost                                    # m/s per wheel at full boost
    # Motor shaft rpm at the top speed, 0.5 % headroom so the cap never trims the boost itself.
    motor_rpm = top / (2.0 * math.pi * radius) * 60.0 * gear * 1.005

    driver_overrides = {
        "wheel_radius": radius,
        "track_width": track,
        "max_linear_vel": top,
        "max_angular_vel": 2.0 * top / track,               # spinning in place at full stick
        "max_motor_rpm": motor_rpm,
        "linear_accel": lin_accel,
        "linear_decel": lin_decel,
        "angular_accel": ang_accel,
        "angular_decel": ang_decel,
        "publish_tf": odom_tf,
    }
    teleop_overrides = {
        "normal_speed": normal,
        "boost_factor": boost,
        "hard_limit": top,
        "track_width": track,
    }
    if gamepad:
        # The gamepad sender runs on this PC; packets from any other computer (an old laptop
        # sender left running) must not mix in.
        teleop_overrides["allow_ip"] = "127.0.0.1"
    if mux:
        # The idle zero stream (50 Hz, priority 100) would block autonomy for ever; with the mux the
        # teleop publishes only while armed. The driver's own cmd_vel timeout still stops the robot.
        teleop_overrides["publish_idle_zero"] = False
    nodes = [
        Node(
            package="roboteq_driver",
            executable="roboteq_node",
            name="roboteq_driver",
            output="screen",
            parameters=[roboteq_params, driver_overrides],
        ),
        Node(
            package="udp_teleop",
            executable="udp_teleop_node",
            name="udp_teleop",
            output="screen",
            parameters=[teleop_params, teleop_overrides],
            remappings=[("cmd_vel", "/cmd_vel_teleop")] if mux else [],
        ),
    ]
    if mux:
        nodes.append(
            Node(
                package="twist_mux",
                executable="twist_mux",
                name="twist_mux",
                output="screen",
                parameters=[mux_params],
                remappings=[("cmd_vel_out", "/cmd_vel")],
            )
        )
    if plc:
        # Lights only; a missing PLC just logs warnings and never affects driving.
        nodes.append(
            Node(
                package="plc_driver",
                executable="plc_node",
                name="plc_driver",
                output="screen",
                parameters=[plc_params],
            )
        )
    if gamepad:
        nodes.append(
            Node(
                package="gamepad_udp_sender",
                executable="gamepad_udp_sender",
                name="gamepad_udp_sender",
                output="screen",
                parameters=[gamepad_params],
            )
        )
    return nodes


def generate_launch_description():
    config = os.path.join(get_package_share_directory("bringup"), "config")

    def arg(name, default, desc):
        return DeclareLaunchArgument(name, default_value=str(default), description=desc)

    return LaunchDescription(
        [
            arg("roboteq_params", os.path.join(config, "roboteq.yaml"), "Roboteq driver parameters"),
            arg("teleop_params", os.path.join(config, "udp_teleop.yaml"), "UDP teleop parameters"),
            arg("gamepad", "false", "Also read the gamepad attached to this PC (gamepad_udp_sender)"),
            # The EKF (localization package) publishes odom -> base_link; two publishers would fight.
            arg("odom_tf", "true", "Driver publishes odom -> base_link (set false when the EKF runs)"),
            arg("plc", "true", "Also start plc_driver (main light over Modbus TCP)"),
            arg("mux", "false", "Start twist_mux: teleop on /cmd_vel_teleop, autonomy on /cmd_vel_auto"),
            arg("twist_mux_params", os.path.join(config, "twist_mux.yaml"), "twist_mux parameters"),
            arg("plc_params", os.path.join(config, "plc.yaml"), "PLC driver parameters"),
            arg("gamepad_params", os.path.join(config, "gamepad_udp_sender.yaml"),
                "Gamepad sender parameters"),
            # 0.40 / x2 = 0.80 m/s are the limits of the old robot_alici.py (200 and 400 of 1000
            # of MXRPM 2865 on a 15:1 gearbox and 0.10 m wheels).
            arg("normal_speed", 0.50, "Per-wheel speed at full stick, m/s"),
            arg("boost_factor", 3.0, "Full stick with boost held = normal_speed * this"),
            # The old script's ramps were about 1.6 m/s^2 up and 6 m/s^2 down.
            arg("linear_accel", 1.0, "Speed-up limit, m/s^2"),
            arg("linear_decel", 2.0, "Slow-down limit, m/s^2"),
            arg("angular_accel", 2.0, "Turn speed-up limit, rad/s^2"),
            arg("angular_decel", 4.0, "Turn slow-down limit, rad/s^2"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
