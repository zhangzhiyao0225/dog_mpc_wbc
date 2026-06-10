import os

import launch
import launch_ros.actions
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    legged_robot_share = get_package_share_directory("ocs2_legged_robot")
    legged_robot_ros_share = get_package_share_directory("ocs2_legged_robot_ros")
    assets_share = get_package_share_directory("ocs2_robotic_assets")

    task_file = legged_robot_share + "/config/x30/mpc/task.info"
    reference_file = legged_robot_share + "/config/x30/command/reference.info"
    urdf_file = assets_share + "/resources/x30/urdf/x30_ocs2.urdf"
    gait_file = legged_robot_share + "/config/command/gait.info"
    common_parameters = [{
        "taskFile": task_file,
        "referenceFile": reference_file,
        "urdfFile": urdf_file,
        "gaitCommandFile": gait_file,
    }]

    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument("rviz", default_value="true"),
        launch.actions.DeclareLaunchArgument("multiplot", default_value="false"),
        launch.actions.DeclareLaunchArgument("record_amp", default_value="false"),
        launch.actions.DeclareLaunchArgument(
            "amp_output",
            default_value=os.path.expanduser("~/x30_amp/x30_motion.txt"),
        ),
        launch.actions.DeclareLaunchArgument(
            "amp_frame_duration", default_value="0.041666666666666664"
        ),
        launch.actions.DeclareLaunchArgument(
            "amp_autosave_interval", default_value="2.0"
        ),
        launch.actions.DeclareLaunchArgument("record_yaml", default_value="false"),
        launch.actions.DeclareLaunchArgument(
            "yaml_output",
            default_value=os.path.expanduser("~/x30_yaml/x30_motion.yaml"),
        ),
        launch.actions.DeclareLaunchArgument("yaml_frame_duration", default_value="0.005"),
        launch.actions.DeclareLaunchArgument(
            "yaml_autosave_interval", default_value="2.0"
        ),
        launch.actions.DeclareLaunchArgument("yaml_weight", default_value="1.0"),
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                legged_robot_ros_share + "/launch/legged_robot_sqp.launch.py"
            ),
            launch_arguments={
                "rviz": launch.substitutions.LaunchConfiguration("rviz"),
                "multiplot": launch.substitutions.LaunchConfiguration("multiplot"),
                "taskFile": task_file,
                "referenceFile": reference_file,
                "urdfFile": urdf_file,
                "gaitCommandFile": gait_file,
                "visualizationBaseFrame": "base_link",
            }.items(),
        ),
        launch_ros.actions.Node(
            package="ocs2_legged_robot_ros",
            executable="legged_robot_amp_recorder",
            name="legged_robot_amp_recorder",
            output="screen",
            condition=launch.conditions.IfCondition(
                launch.substitutions.LaunchConfiguration("record_amp")
            ),
            parameters=common_parameters + [{
                "output_file": launch.substitutions.LaunchConfiguration(
                    "amp_output"
                ),
                "frame_duration": launch.substitutions.LaunchConfiguration(
                    "amp_frame_duration"
                ),
                "autosave_interval": launch.substitutions.LaunchConfiguration(
                    "amp_autosave_interval"
                ),
                "auto_start": True,
            }],
        ),
        launch_ros.actions.Node(
            package="ocs2_legged_robot_ros",
            executable="legged_robot_yaml_recorder",
            name="legged_robot_yaml_recorder",
            output="screen",
            condition=launch.conditions.IfCondition(
                launch.substitutions.LaunchConfiguration("record_yaml")
            ),
            parameters=common_parameters + [{
                "output_file": launch.substitutions.LaunchConfiguration(
                    "yaml_output"
                ),
                "frame_duration": launch.substitutions.LaunchConfiguration(
                    "yaml_frame_duration"
                ),
                "autosave_interval": launch.substitutions.LaunchConfiguration(
                    "yaml_autosave_interval"
                ),
                "weight": launch.substitutions.LaunchConfiguration("yaml_weight"),
                "auto_start": True,
            }],
        ),
    ])
