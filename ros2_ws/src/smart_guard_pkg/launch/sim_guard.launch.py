"""Launch file for Smart Guard simulation (smart_guard_node + radar_simulator_node + RViz2)."""

import inspect
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

try:
    from launch_ros.parameter_descriptions import ParameterValue
except ImportError:
    ParameterValue = None


def _typed_param(substitution, value_type):
    if ParameterValue is not None:
        return ParameterValue(substitution, value_type=value_type)
    return substitution


def _make_node(
    package,
    executable,
    name,
    parameters=None,
    arguments=None,
    condition=None,
    output="screen",
):
    """Create a launch_ros Node compatible with both ROS 2 Dashing and Humble/Jazzy."""
    sig_params = inspect.signature(Node.__init__).parameters
    kwargs = {"package": package, "output": output}
    if "executable" in sig_params:
        kwargs["executable"] = executable
    else:
        kwargs["node_executable"] = executable
    if "name" in sig_params:
        kwargs["name"] = name
    else:
        kwargs["node_name"] = name
    if parameters is not None:
        kwargs["parameters"] = parameters
    if arguments is not None:
        kwargs["arguments"] = arguments
    if condition is not None:
        kwargs["condition"] = condition
    return Node(**kwargs)


def generate_launch_description():
    pkg_share = get_package_share_directory("smart_guard_pkg")
    params_file = os.path.join(pkg_share, "config", "smart_guard_params.yaml")
    rviz_config = os.path.join(pkg_share, "config", "smart_guard.rviz")

    sim_mode_arg = DeclareLaunchArgument(
        "sim_mode",
        default_value="scripted",
        description="Simulator mode: 'scripted' or 'interactive'",
    )
    loop_script_arg = DeclareLaunchArgument(
        "loop_script",
        default_value="false",
        description="Whether to loop the scripted simulation scenario",
    )
    use_rviz_arg = DeclareLaunchArgument(
        "use_rviz",
        default_value="true",
        description="Whether to start RViz2 with the Smart Guard marker view",
    )
    static_timeout_arg = DeclareLaunchArgument(
        "static_timeout_sec",
        default_value="10.0",
        description="Seconds a locked target must stay static before STATIC_ALERT",
    )

    smart_guard_node = _make_node(
        package="smart_guard_pkg",
        executable="smart_guard_node",
        name="smart_guard_node",
        parameters=[
            params_file,
            {
                "static_timeout_sec": _typed_param(
                    LaunchConfiguration("static_timeout_sec"), float
                )
            },
        ],
    )

    radar_sim_node = _make_node(
        package="smart_guard_pkg",
        executable="radar_simulator_node",
        name="radar_simulator_node",
        parameters=[
            {
                "mode": LaunchConfiguration("sim_mode"),
                "loop_script": _typed_param(LaunchConfiguration("loop_script"), bool),
                "publish_rate_hz": 10.0,
            }
        ],
    )

    rviz_node = _make_node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_config],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    return LaunchDescription(
        [
            sim_mode_arg,
            loop_script_arg,
            use_rviz_arg,
            static_timeout_arg,
            smart_guard_node,
            radar_sim_node,
            rviz_node,
        ]
    )
