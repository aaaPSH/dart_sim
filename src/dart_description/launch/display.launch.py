from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    description_dir = Path(get_package_share_directory("dart_description"))
    urdf_path = description_dir / "urdf" / "square_dart_cross_tail.urdf"
    robot_description = urdf_path.read_text()

    arg_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="设为 'true' 则使用 Gazebo 仿真时钟。",
    )

    sim_time_param = {"use_sim_time": LaunchConfiguration("use_sim_time")}

    return LaunchDescription(
        [
            arg_use_sim_time,
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": robot_description}, sim_time_param],
                output="screen",
            ),
            Node(
                package="joint_state_publisher_gui",
                executable="joint_state_publisher_gui",
                parameters=[sim_time_param],
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                parameters=[sim_time_param],
                output="screen",
            ),
        ]
    )
