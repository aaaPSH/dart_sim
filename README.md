# Dart 仿真工作空间

这是一个基于 ROS 2 和 Gazebo 的飞镖发射与制导仿真工作空间。

## 环境准备

请先确保已经安装 ROS 2、Gazebo 以及项目所需依赖，并在工作空间根目录执行：

```bash
cd /home/panshenghe/dart_sim_ws
source /opt/ros/$ROS_DISTRO/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

## 编译

```bash
cd /home/panshenghe/dart_sim_ws
colcon build --symlink-install
source install/setup.bash
```

每次重新打开终端后，需要重新加载环境：

```bash
source /opt/ros/$ROS_DISTRO/setup.bash
source /home/panshenghe/dart_sim_ws/install/setup.bash
```

## 启动仿真

在第一个终端启动 Gazebo、发射架和发射控制器：

```bash
cd /home/panshenghe/dart_sim_ws
source /opt/ros/$ROS_DISTRO/setup.bash
source install/setup.bash
ros2 launch dart_launcher gazebo_launcher.launch.py
```

无界面启动：

```bash
ros2 launch dart_launcher gazebo_launcher.launch.py gui:=false
```

如果需要运行制导节点，在第二个终端执行：

```bash
cd /home/panshenghe/dart_sim_ws
source /opt/ros/$ROS_DISTRO/setup.bash
source install/setup.bash
ros2 launch dart_guidance guidance.launch.py
```

## 启动脚本：调整角度并发射

在仿真启动后，在第三个终端执行 `fire_dart.py`。例如，设置偏航角 `5` 度、俯仰角 `30` 度，并以 `25 m/s` 发射：

```bash
cd /home/panshenghe/dart_sim_ws
source /opt/ros/$ROS_DISTRO/setup.bash
source install/setup.bash
python3 src/dart_launcher/scripts/fire_dart.py --yaw 5 --pitch 30 --speed 25
```

常用命令：

```bash
# 仅修改角度并重新装填，不发射
python3 src/dart_launcher/scripts/fire_dart.py --yaw 10 --pitch 45 --load-only

# 使用当前角度，以 25 m/s 发射
python3 src/dart_launcher/scripts/fire_dart.py --speed 25

# 修改偏航角后，以 20 m/s 发射
python3 src/dart_launcher/scripts/fire_dart.py --yaw -15 --speed 20

# 修改俯仰角后，以 30 m/s 发射
python3 src/dart_launcher/scripts/fire_dart.py --pitch 60 --speed 30

# 发射时增加绕飞镖 +x 轴的滚转角速度扰动
python3 src/dart_launcher/scripts/fire_dart.py --speed 25 --roll-rate 720
```

查看脚本的完整参数：

```bash
python3 src/dart_launcher/scripts/fire_dart.py --help
```

## 常用启动参数

`gazebo_launcher.launch.py` 支持以下参数：

```bash
# 使用自定义 Gazebo 世界
ros2 launch dart_launcher gazebo_launcher.launch.py world:=/path/to/my.world

# 使用自定义仿真参数
ros2 launch dart_launcher gazebo_launcher.launch.py params:=/path/to/custom.yaml

# 让导引信标使用末端移动模式
ros2 launch dart_launcher gazebo_launcher.launch.py target_motion_mode:=terminal
```

