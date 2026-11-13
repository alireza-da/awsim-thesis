"""V2X testbed: OBU emulator + channel emulator, optionally recording a bag.

    ros2 launch cav_v2x testbed.launch.py
    ros2 launch cav_v2x testbed.launch.py record:=true
    ros2 launch cav_v2x testbed.launch.py config:=/ws/my_experiment.yaml

AWSIM must be in Play: both nodes run on simulation time from /clock.
"""
import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Everything an experiment needs to be re-evaluated offline.
RECORD_TOPICS = r"^/(clock|awsim/ground_truth/(actors|plans)|v2x/.*|vehicle/status/velocity_status)$"


def generate_launch_description():
    default_config = os.path.join(get_package_share_directory("cav_v2x"), "config", "testbed.yaml")
    config = LaunchConfiguration("config")
    bag_dir = os.path.join(os.getcwd(), "bags", datetime.now().strftime("testbed_%Y%m%d_%H%M%S"))

    common = {"use_sim_time": True}
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config),
        DeclareLaunchArgument("record", default_value="false"),
        Node(package="cav_v2x", executable="obu_emulator", name="obu_emulator",
             parameters=[config, common], output="screen"),
        Node(package="cav_v2x", executable="channel_emulator", name="channel_emulator",
             parameters=[config, common], output="screen"),
        ExecuteProcess(
            cmd=["ros2", "bag", "record", "--use-sim-time", "-e", RECORD_TOPICS, "-o", bag_dir],
            condition=IfCondition(LaunchConfiguration("record")),
            output="screen"),
    ])
