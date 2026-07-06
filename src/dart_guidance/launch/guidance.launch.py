"""制导节点启动文件。

启动:
  - dart_guidance_node（C++）— 绿色信标检测、卡尔曼滤波、比例导引

用法
-----
  # 默认参数
  ros2 launch dart_guidance guidance.launch.py

  # 自定义参数文件
  ros2 launch dart_guidance guidance.launch.py params:=/path/to/custom.yaml
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    guidance_dir = Path(get_package_share_directory("dart_guidance"))
    default_params_path = guidance_dir / "config" / "guidance_params.yaml"

    arg_params = DeclareLaunchArgument(
        "params",
        default_value=str(default_params_path),
        description="ROS 参数 YAML 文件路径。",
    )
    arg_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="true",
        description="设为 'true' 则使用 Gazebo 仿真时钟。",
    )

    node_guidance = Node(
        package="dart_guidance",
        executable="dart_guidance_node",
        name="dart_guidance",
        parameters=[
            LaunchConfiguration("params"),
            {"use_sim_time": LaunchConfiguration("use_sim_time")},
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            arg_params,
            arg_use_sim_time,
            node_guidance,
        ]
    )
