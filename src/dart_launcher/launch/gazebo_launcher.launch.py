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
    default_world_path = launcher_dir / "worlds" / "dart_guidance_light.world"
    robot_description = urdf_path.read_text()

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo_dir / "launch" / "gzserver.launch.py")),
        launch_arguments={"world": LaunchConfiguration("world")}.items(),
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
            DeclareLaunchArgument(
                "world",
                default_value=str(default_world_path),
                description="Gazebo world file to load.",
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
            Node(
                package="dart_guidance_cpp",
                executable="dart_guidance_node",
                name="dart_guidance",
                parameters=[
                    {
                        "image_topic": "/dart_projectile/nose_camera/image_raw",
                        "imu_topic": "/dart_projectile/imu/data",
                        "gyro_topic": "/dart_projectile/gyro/data",
                        "pitch_overload_topic": "/dart_launcher/pitch_overload_g",
                        "yaw_overload_topic": "/dart_launcher/yaw_overload_g",
                        "fov_x_deg": 90.0,
                        "fov_y_deg": 73.74,
                        "yaw_output_sign": -1.0,
                        "pitch_output_sign": 1.0,
                        "max_overload_g": 6.0,
                        "detector_min_area": 3.0,
                        "detector_min_circularity": 0.2,
                        "detector_max_aspect_ratio_diff": 0.8,
                        "detector_fallback_min_area": 1.0,
                        "detector_median_kernel": 1,
                    }
                ],
                output="screen",
            ),
        ]
    )
