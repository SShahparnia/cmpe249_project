"""Nav2 for the benchmark, composed: every Nav2 server in one process.

    ros2 launch harness/launch/nav2_composed.launch.py params_file:=configs/nav2.yaml use_sim_time:=true

Same nodes and parameters as turtlebot4_navigation's nav2.launch.py (which includes nav2_bringup's
navigation_launch.py with use_composition False and remaps the costmaps' scan topics), but with
use_composition True and the container that nav2_bringup's bringup_launch.py would start.

Why (2026-11-29): with Gazebo on the sim PC and the stack on the Jetson (Block E), every ROS
process on the Jetson receives its own copy of /clock and /tf over the USB link. At RTF ~1 the
packet rate made Windows' RNDIS driver reset the link (NDIS event 10400) and Nav2 never came up.
One Nav2 process instead of ~9 cuts that fan-out. Composition is nav2_bringup's own default
(bringup_launch.py), so the servers and their behaviour are unchanged; used on every machine.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap

CONTAINER = "nav2_container"


def generate_launch_description():
    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    nav2_launch = os.path.join(get_package_share_directory("nav2_bringup"), "launch", "navigation_launch.py")
    container = Node(
        name=CONTAINER, package="rclcpp_components", executable="component_container_isolated",
        parameters=[params_file, {"autostart": True, "use_sim_time": use_sim_time}],
        remappings=[("/tf", "tf"), ("/tf_static", "tf_static")],
        output="screen")
    nav2 = GroupAction([
        # As turtlebot4_navigation/nav2.launch.py. NOTE: in composition these remaps reach only the
        # loaded servers, not the costmap nodes they create, so configs/nav2.yaml names /scan
        # absolutely (without that the costmaps got no lidar: 2026-11-29, runs set aside).
        SetRemap("/global_costmap/scan", "/scan"),
        SetRemap("/local_costmap/scan", "/scan"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            launch_arguments={"use_sim_time": use_sim_time, "params_file": params_file,
                              "use_composition": "True", "container_name": CONTAINER,
                              "autostart": "True", "namespace": ""}.items()),
    ])
    return LaunchDescription([
        DeclareLaunchArgument("params_file", description="Nav2 parameter file (configs/nav2.yaml)"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        container, nav2])
