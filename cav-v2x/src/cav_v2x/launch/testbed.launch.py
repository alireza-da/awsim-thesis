"""V2X testbed: OBU emulator -> attack injector -> channel emulator -> ego app, optionally recording a bag.

    ros2 launch cav_v2x testbed.launch.py                       # honest baseline
    ros2 launch cav_v2x testbed.launch.py record:=true
    ros2 launch cav_v2x testbed.launch.py attack:=const_pos_offset attacker_fraction:=0.3 record:=true
    ros2 launch cav_v2x testbed.launch.py config:=/ws/my_experiment.yaml
    ros2 launch cav_v2x testbed.launch.py ego_app:=false        # V2X layer only

attack / attacker_fraction / attackers override the config file. Attack names:
cav_v2x.attacks.CATALOGUE. Bag directories are named after the attack.

AWSIM must be in Play: all nodes run on simulation time from /clock.
"""
import os
from datetime import datetime

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node

# Everything an experiment needs to be re-evaluated offline.
# Only the ego's inbox: with receivers ["*"] every station has one (about 30x the rx traffic).
RECORD_TOPICS = r"^/(clock|awsim/ground_truth/(actors|plans)|cav/.*|v2x/(?!rx/(?!ego/)).*|vehicle/status/velocity_status)$"


def generate_launch_description():
    default_config = os.path.join(get_package_share_directory("cav_v2x"), "config", "testbed.yaml")
    config = LaunchConfiguration("config")
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    bag_dir = PythonExpression(["'", os.path.join(os.getcwd(), "bags", "testbed_"), stamp, "' + ('' if '",
                                LaunchConfiguration("attack"), "' in ('', 'none') else '_' + '",
                                LaunchConfiguration("attack"), "')"])

    common = {"use_sim_time": True}
    attack_overrides = {
        "attack": LaunchConfiguration("attack"),
        "attacker_fraction": ParameterValue(LaunchConfiguration("attacker_fraction"), value_type=float),
    }
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_config),
        DeclareLaunchArgument("record", default_value="false"),
        DeclareLaunchArgument("attack", default_value="none"),
        DeclareLaunchArgument("attacker_fraction", default_value="0.0"),
        DeclareLaunchArgument("ego_app", default_value="true"),
        Node(package="cav_v2x", executable="obu_emulator", name="obu_emulator",
             parameters=[config, common, {"tx_topic": "/v2x/obu"}], output="screen"),
        Node(package="cav_v2x", executable="attack_injector", name="attack_injector",
             parameters=[config, common, attack_overrides], output="screen"),
        Node(package="cav_v2x", executable="channel_emulator", name="channel_emulator",
             parameters=[config, common], output="screen"),
        Node(package="cav_v2x", executable="ego_app", name="ego_app",
             parameters=[config, common], output="screen",
             condition=IfCondition(LaunchConfiguration("ego_app"))),
        ExecuteProcess(
            cmd=["ros2", "bag", "record", "--use-sim-time", "-e", RECORD_TOPICS, "-o", bag_dir],
            condition=IfCondition(LaunchConfiguration("record")),
            output="screen"),
    ])
