import launch
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    legged_robot_share = get_package_share_directory("ocs2_legged_robot")
    legged_robot_ros_share = get_package_share_directory("ocs2_legged_robot_ros")
    assets_share = get_package_share_directory("ocs2_robotic_assets")

    return launch.LaunchDescription([
        launch.actions.DeclareLaunchArgument(name="rviz", default_value="true"),
        launch.actions.DeclareLaunchArgument(name="multiplot", default_value="false"),
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                legged_robot_ros_share + "/launch/legged_robot_sqp.launch.py"
            ),
            launch_arguments={
                "rviz": launch.substitutions.LaunchConfiguration("rviz"),
                "multiplot": launch.substitutions.LaunchConfiguration("multiplot"),
                "taskFile": legged_robot_share + "/config/sr01/mpc/task.info",
                "referenceFile": legged_robot_share + "/config/sr01/command/reference.info",
                "urdfFile": assets_share + "/resources/sr01/urdf/sr01_ocs2.urdf",
                "gaitCommandFile": legged_robot_share + "/config/command/gait.info",
            }.items(),
        ),
    ])
