from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    launcher_dir = Path(get_package_share_directory("dart_launcher"))
    gazebo_dir = Path(get_package_share_directory("gazebo_ros"))
    urdf_path = launcher_dir / "urdf" / "pitch_dart_launcher.urdf"
    robot_description = urdf_path.read_text()

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo_dir / "launch" / "gzserver.launch.py"))
    )
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo_dir / "launch" / "gzclient.launch.py")),
        condition=IfCondition(LaunchConfiguration("gui")),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "gui",
                default_value="true",
                description='Set to "false" to run headless.',
            ),
            gzserver,
            gzclient,
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[{"robot_description": robot_description}],
                output="screen",
            ),
            Node(
                package="dart_launcher",
                executable="launcher_controller",
                parameters=[
                    {
                        "use_gazebo": True,
                        "dart_model_name": "dart_projectile",
                    }
                ],
                output="screen",
            ),
        ]
    )
