"""发射仿真启动文件 — Gazebo + 发射架 + 发射控制器。

启动以下节点:
  - Gazebo server + 导引信标世界
  - Gazebo client（可选，默认开启）
  - robot_state_publisher（发射架 URDF）
  - launcher_controller — 生成飞镖、发射、移动导引信标

用法
-----
  # 完整仿真（带 GUI）
  ros2 launch dart_launcher gazebo_launcher.launch.py

  # 无界面模式（更快）
  ros2 launch dart_launcher gazebo_launcher.launch.py gui:=false

  # 自定义世界
  ros2 launch dart_launcher gazebo_launcher.launch.py world:=/path/to/my.world

  # 自定义参数文件
  ros2 launch dart_launcher gazebo_launcher.launch.py params:=/path/to/custom.yaml

  # 末端移动目标：检测到飞镖发出 1.2s 后开始移动
  ros2 launch dart_launcher gazebo_launcher.launch.py target_motion_mode:=terminal

注意: 制导节点需单独启动:
  ros2 launch dart_guidance guidance.launch.py
"""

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
    default_params_path = launcher_dir / "config" / "dart_sim_params.yaml"
    robot_description = urdf_path.read_text()

    # ---- 启动参数 ----
    arg_gui = DeclareLaunchArgument(
        "gui", default_value="true", description="设为 'false' 则不启动 GUI。"
    )
    arg_world = DeclareLaunchArgument(
        "world",
        default_value=str(default_world_path),
        description="Gazebo 世界文件 (*.world) 路径。",
    )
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
    arg_target_motion_mode = DeclareLaunchArgument(
        "target_motion_mode",
        default_value="random",
        description="目标运动模式: random 或 terminal。",
    )

    # ---- 公共参数 ----
    sim_time_param = {"use_sim_time": LaunchConfiguration("use_sim_time")}

    # ---- Gazebo ----
    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo_dir / "launch" / "gzserver.launch.py")),
        launch_arguments={"world": LaunchConfiguration("world")}.items(),
    )
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(gazebo_dir / "launch" / "gzclient.launch.py")),
        condition=IfCondition(LaunchConfiguration("gui")),
    )

    # ---- 节点 ----
    node_rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}, sim_time_param],
        output="screen",
    )

    node_launcher = Node(
        package="dart_launcher",
        executable="launcher_controller",
        parameters=[
            LaunchConfiguration("params"),
            {"guidance_light_motion_mode": LaunchConfiguration("target_motion_mode")},
            sim_time_param,
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            arg_gui,
            arg_world,
            arg_params,
            arg_use_sim_time,
            arg_target_motion_mode,
            gzserver,
            gzclient,
            node_rsp,
            node_launcher,
        ]
    )
