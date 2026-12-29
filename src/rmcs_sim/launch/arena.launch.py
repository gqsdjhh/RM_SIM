from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from launch import LaunchDescription


def generate_launch_description():
    defaults = {
        "scenario": "start",
        "seed": "2027",
        "port": "8765",
        "web": "true",
        "autoplay": "false",
        "config_path": "",
        "return_home_config": "",
        "ros_robots": "",
        "red_strategy": "balanced",
        "blue_strategy": "guard",
    }
    types = {"seed": int, "port": int, "web": bool, "autoplay": bool}
    params = {
        k: ParameterValue(LaunchConfiguration(k), value_type=types.get(k, str)) for k in defaults
    }
    return LaunchDescription(
        [
            *(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
            Node(
                package="rmcs_sim",
                executable="arena",
                namespace="rm_sim",
                parameters=[params],
                output="screen",
            ),
        ]
    )
