from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    launcher_dir = Path(get_package_share_directory("dart_launcher"))
    urdf_path = launcher_dir / "urdf" / "pitch_dart_launcher.urdf"
    robot_description = urdf_path.read_text()

    return LaunchDescription(
        [
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": robot_description}],
                output="screen",
            ),
            Node(
                package="dart_launcher",
                executable="launcher_controller",
                parameters=[{"use_gazebo": False}],
                output="screen",
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                output="screen",
            ),
        ]
    )
