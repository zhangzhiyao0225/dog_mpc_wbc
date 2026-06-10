import os

import launch
import launch_ros.actions
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    legged_robot_share = get_package_share_directory("ocs2_legged_robot")
    legged_robot_ros_share = get_package_share_directory("ocs2_legged_robot_ros")
    assets_share = get_package_share_directory("ocs2_robotic_assets")

    task_file = legged_robot_share + "/config/sr01/mpc/task.info"
    reference_file = legged_robot_share + "/config/sr01/command/reference.info"
    urdf_file = assets_share + "/resources/sr01/urdf/sr01_ocs2.urdf"
    gait_file = legged_robot_share + "/config/command/gait.info"
    rviz_config = legged_robot_ros_share + "/rviz/legged_robot.rviz"
    dds_library_path = "/home/huahui/zzy/robot_control/mujoco_dog/lib/dds"
    existing_library_path = os.environ.get("LD_LIBRARY_PATH", "")
    dds_environment = {
        "LD_LIBRARY_PATH": (
            dds_library_path + ":" + existing_library_path
            if existing_library_path
            else dds_library_path
        )
    }
    common_parameters = [{
        "taskFile": task_file,
        "referenceFile": reference_file,
        "urdfFile": urdf_file,
        "gaitCommandFile": gait_file,
    }]

    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument("rviz", default_value="true"),
        launch.actions.DeclareLaunchArgument(
            "enable_commands", default_value="false"
        ),
        launch.actions.DeclareLaunchArgument(
            "allow_mpc_commands", default_value="false"
        ),
        launch_ros.actions.Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            arguments=[urdf_file],
        ),
        launch_ros.actions.Node(
            package="rviz2",
            executable="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
            condition=launch.conditions.IfCondition(
                launch.substitutions.LaunchConfiguration("rviz")
            ),
        ),
        launch_ros.actions.Node(
            package="ocs2_legged_robot_ros",
            executable="legged_robot_sqp_mpc",
            name="legged_robot_sqp_mpc",
            output="screen",
            parameters=common_parameters,
        ),
        launch_ros.actions.Node(
            package="ocs2_legged_robot_ros",
            executable="legged_robot_dds_mrt",
            name="legged_robot_dds_mrt",
            output="screen",
            additional_env=dds_environment,
            parameters=common_parameters + [{
                "enable_commands": launch.substitutions.LaunchConfiguration(
                    "enable_commands"
                ),
                "allow_mpc_commands": launch.substitutions.LaunchConfiguration(
                    "allow_mpc_commands"
                ),
                "reset_on_start": True,
                # MPC uses inverse-dynamics torque feedforward plus moderate PD.
                # Do not copy these simulation gains to real hardware.
                "dds_pd.kp": 80.0,
                "dds_pd.kd": 3.0,
                "dds_pd.torque_limit": 80.0,
                # Reset hold remains deliberately stiff in simulation.
                "reset_pd.kp": 1000.0,
                "reset_pd.kd": 3.0,
                "reset_pd.torque_limit": 120.0,
                "base_state_timeout_ms": 100,
                "safety.max_base_tilt": 0.65,
                "safety.min_base_height": 0.20,
                "safety.max_base_height": 0.90,
                "safety.max_joint_position_step": 0.25,
                "safety.max_joint_velocity": 2.0,
            }],
        ),
        launch_ros.actions.Node(
            package="ocs2_legged_robot_ros",
            executable="legged_robot_target",
            name="legged_robot_target",
            output="screen",
            prefix="gnome-terminal --",
            parameters=common_parameters,
        ),
        launch_ros.actions.Node(
            package="ocs2_legged_robot_ros",
            executable="legged_robot_gait_command",
            name="legged_robot_gait_command",
            output="screen",
            prefix="gnome-terminal --",
            parameters=common_parameters,
        ),
    ])

