"""roadmap-explorer for the benchmark (Module 7 fallback).

    ros2 launch harness/launch/roadmap.launch.py params_file:=<run>/params/roadmap.yaml

Starts roadmap_exploration_server with the package's TB3 parameter file and then our override
file (configs/methods/roadmap.yaml as written by harness/run.py), its lifecycle manager, and
harness/scripts/start_roadmap.py, which sends the Explore goal once the server is up.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    pkg = get_package_share_directory("roadmap_explorer")
    pkg_params = os.path.join(pkg, "params", "tb3_exploration_params.yaml")
    params_file = LaunchConfiguration("params_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    server = Node(
        package="roadmap_explorer", executable="roadmap_exploration_server",
        name="roadmap_explorer_node", output="screen",
        parameters=[pkg_params, params_file, {"use_sim_time": use_sim_time}])
    lifecycle = Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="lifecycle_manager_exploration", output="screen",
        parameters=[{"autostart": True}, {"node_names": ["roadmap_explorer_node"]},
                    {"use_sim_time": use_sim_time}])
    starter = ExecuteProcess(
        cmd=["python3", os.path.join(HERE, "..", "scripts", "start_roadmap.py"),
             "--ros-args", "-p", ["use_sim_time:=", use_sim_time]],
        output="screen")
    return LaunchDescription([
        DeclareLaunchArgument("params_file", description="override parameter file"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        server, lifecycle, starter])
