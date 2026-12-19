# COD RM2026 Behavior Tree

基于 ROS 2 和 BehaviorTree.CPP 的 RoboMaster 2026 赛季哨兵机器人行为决策系统。

## 项目简介

本项目为 RoboMaster 哨兵机器人提供自主决策能力，通过行为树（Behavior Tree）框架实现导航、巡逻、血量监测、区域判断等策略逻辑，并通过串口与嵌入式系统通信获取裁判系统数据。

## 决策代码导航

| 修改内容 | 位置 |
|---|---|
| 启动入口、行为树注册、黑板初值 | [main.cpp](COD_Behavior/src/main.cpp)、[runtime](COD_Behavior/src/runtime) |
| 裁判状态、超时、回血阈值与命令 | [referee](COD_Behavior/src/referee) |
| 目标发布、到达判断、Nav2 Action | [navigation](COD_Behavior/src/navigation) |
| CSV 解析、航点循环和等待 | [patrol](COD_Behavior/src/patrol)、[巡逻说明](COD_Behavior/docs/PubNav2Goal_Patrol.md) |
| 目标和地图订阅、追击选点、RViz 标记 | [pursuit](COD_Behavior/src/pursuit) |
| 行为树、运行参数、视图 | [trees](COD_Behavior/trees)、[config](COD_Behavior/config)、[rviz](COD_Behavior/rviz) |
| 手动演示、单元测试和集成测试 | [demo](COD_Behavior/demo)、[test](COD_Behavior/test) |

`tree_1` 的主循环依次执行 ROS 回调和行为树 tick。新增节点在对应业务目录内注册。裁判状态、航点解析和追击选点编入 `decision_logic`，可直接运行 [单元测试](COD_Behavior/test/unit/test_decision_logic.cpp)，无需启动 ROS 节点。

## 环境要求

本项目基于 Ubuntu 22.04 及以上版本开发，需要安装 ROS 2（支持 Humble / Iron / Jazzy）以及对应版本的 Nav2 导航栈。行为树框架使用 BehaviorTree.CPP 4.x，代码采用 C++20 标准编写，构建工具要求 CMake 3.8 以上。

## 环境配置

### 1. 安装 ROS 2

参考 [ROS 2 官方文档](https://docs.ros.org/en/humble/Installation.html) 安装对应版本。

### 2. 安装系统依赖

```bash
sudo apt update
sudo apt install -y \
  ros-${ROS_DISTRO}-nav2-bringup \
  ros-${ROS_DISTRO}-nav2-msgs \
  ros-${ROS_DISTRO}-behaviortree-cpp \
  ros-${ROS_DISTRO}-tf2-geometry-msgs \
  ros-${ROS_DISTRO}-example-interfaces \
  libfmt-dev \
  libboost-dev
```

### 3. 克隆项目

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src # 创建工作环境
git clone https://gitee.com/codnavgation/cod_-rm2026_-behavior-tree.git
```

## 编译

### Ubuntu 24.04 / ROS 2 Jazzy

在项目根目录执行以下命令，统一使用默认的 `build/`、`install/` 和 `log/` 目录。

```bash
source /opt/ros/jazzy/setup.bash
MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --symlink-install --executor sequential \
  --packages-up-to cod_serial cod_behavior cod_mock
source install/setup.bash
```

每次新开终端时，在项目根目录执行 `source install/setup.bash`。用 `ros2 pkg prefix cod_behavior` 确认路径指向当前项目的 `install/cod_behavior`。

默认配置中的 `trees/…` 和航点相对路径从安装包的 `share/cod_behavior` 解析。也可以指定绝对路径。旧配置的 `COD_Behavior/cod_bt/…` 仍可加载对应的树。

`decision.launch.py` 只启动行为树节点。Nav2、TF 和裁判系统数据需由外部提供。上车前请检查场地地图、导航点位和巡逻路线。

### 通用工作空间编译

```bash
cd ~/ros2_ws
# 编译全部包
colcon build --symlink-install

# 或仅编译指定包
colcon build --symlink-install --packages-up-to cod_serial cod_behavior cod_mock

# 加载环境
source install/setup.bash
```

## 运行

包内有两个启动入口。[decision.launch.py](COD_Behavior/launch/decision.launch.py) 接入实际话题，[demo.launch.py](COD_Behavior/launch/demo.launch.py) 在 `/pursuit_demo/` 下模拟追击。在终端输入 `ros2 launch cod_behavior d` 后按 Tab 可筛选这两个入口。补全列表中的其他 XML 和 YAML 包含行为树与参数文件。

旧版视觉标记演示保留在源码目录。加载工作空间后，可在仓库根目录运行 `ros2 launch ./COD_Behavior/demo/vision/base_link_marker.launch.py`，可选 `map_demo:=true`。

### 模拟裁判与视觉消息

[COD_Mock](COD_Mock/README.md) 提供终端交互式模拟器。两个终端在仓库根目录分别加载 `source install/setup.bash` 后，执行以下命令即可在隔离话题下测试追击。

```bash
# 终端一，使用外部模拟输入
ros2 launch cod_behavior demo.launch.py external_inputs:=true

# 终端二，出现 mock> 后输入 target 6 0、hp 100、hp 400 或 lost
ros2 run cod_mock sender --demo
```

若要直接向 `/SerialReceiveData` 和 `/tracker/target` 发送消息，使用 `ros2 run cod_mock sender`。请避免和真实串口或视觉节点同时发送同一路消息。

### 前提条件

运行行为树前需要先启动 Nav2 导航栈（提供 action server）：

```bash
# 启动 Nav2（根据实际机器人配置调整）
ros2 launch nav2_bringup bringup_launch.py
```

### 启动行为树决策系统

若启动时报 `Unknown node type: IsTargetValid`，先运行 `ros2 pkg prefix cod_behavior`，检查输出是否指向刚编译的目录。旧版 `tree_1` 即使读到了新版 XML，也无法识别新增节点。在仓库根目录执行 `colcon build --symlink-install --packages-up-to cod_behavior cod_mock` 并重新加载 `source install/setup.bash`。

```bash
source install/setup.bash

# 默认巡逻，使用 cod_pose_front.yaml，等价于 mode:=patrol
ros2 launch cod_behavior decision.launch.py

# 使用 test_pose.yaml，仍会向实际导航话题发布目标
ros2 launch cod_behavior decision.launch.py mode:=test

# 单独启动追击开发树
ros2 launch cod_behavior decision.launch.py mode:=pursuit
```

### 单独运行节点

```bash
# 仅运行行为树节点，显式指定参数文件
ros2 run cod_behavior tree_1 --ros-args \
  --params-file "$(ros2 pkg prefix --share cod_behavior)/config/cod_pose_front.yaml"

# 运行测试节点（模拟裁判系统发布消息）
ros2 run cod_behavior test_1
```

### Groot2 可视化

行为树运行时会在端口 `5555` 开启 Groot2 Publisher，可使用 [Groot2](https://www.behaviortree.dev/groot/) 连接实时查看行为树状态。

运行纯计算测试时，在启用 `BUILD_TESTING` 的工作空间根目录执行以下命令。

```bash
ctest --test-dir build/cod_behavior -R '^test_decision_logic$' --output-on-failure
```

## 配置说明

### PB 追击

[追击开发树](COD_Behavior/trees/pursuit_tree.xml) 不发开局目标，不等待 10 秒，也不读取巡逻 CSV。树仍需要有效的 `/SerialReceiveData`。血量低于 210 时优先回家，补到 350 后会发一次中心点再恢复决策。正常血量下，无目标时等待，有目标后计算追击点。

#### 在 cod_nav 的 RViz 中显示追击目标

仿真、导航和追击树运行后，可以在当前 RViz 里点 **Add → By topic → /debug_attack_pose → MarkerArray**，将 **Fixed Frame** 设为 `map`。展开 **Namespaces**，取消勾选 `candidates` 可隐藏红色采样点。要保留原导航配置，请使用 **File → Save Config As** 另存。

也可以通过 **File → Open Config** 打开决策仓库的 [pursuit_nav.rviz](COD_Behavior/rviz/pursuit_nav.rviz)。该视图适配仿真底盘 `baselink`，保留地图、代价地图和规划路径，默认隐藏采样点。若导航以 `rviz:=false` 启动，可在已加载 ROS 环境的决策仓库根目录单独打开视图。

```bash
rviz2 -d COD_Behavior/rviz/pursuit_nav.rviz --ros-args -p use_sim_time:=true
```

在普通模式的 `cod_mock sender` 终端输入 `target -4.5 -1.5`。蓝球（`enemy`）是敌方位置，蓝圈（`range`）半径取自 `CalculateAttackPose.attack_radius`，默认 0.5 米。绿球（`best`）是选中的导航点。无可用点时蓝球和蓝圈仍显示。输入 `lost` 后标记在约 0.5 秒仿真时间内消失。

这些标记随追击分支刷新，需要有效的裁判消息、跟踪目标、代价地图和 TF。独立演示使用另一个话题 `/pursuit_demo/debug_attack_pose`。

![使用模拟定位和 Nav2 测试追击视图](COD_Behavior/docs/pursuit_nav.png)

#### 独立演示

在仓库根目录运行以下命令。请先关闭占用 Groot2 端口 5555 的其他决策进程。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch cod_behavior demo.launch.py
```

演示运行同一棵追击树，模拟 400 HP、空地图、固定在原点的车身和横向移动的目标。无需串口、视觉或 Nav2。输入、TF、串口命令和导航目标都重映射到 `/pursuit_demo/` 下。演示只验证决策点，车身不会移动。

- RViz 中蓝球是目标，红点是候选点，绿球是选中点，黄色箭头是发出的导航目标。
- 在 RViz 左侧勾选 **Clickable map**，选择 **Publish Point** 后在地图内左键点击。可以连续选点，蓝球移动到最新坐标，停止指定目标 5 秒后恢复自动运动。点击 **Move Camera** 可退出选点。
- 无图形界面时在启动命令末尾加 `rviz:=false`。按 Ctrl+C 退出。

也可在第二个终端直接指定模拟目标。默认半径 0.5 m，指定 `(6, 0)` 时应选中 `(5.5, 0)`。一次发送后保持 5 秒。把 `--once` 换成 `-r 2` 可持续固定目标，按 Ctrl+C 停止发送。

```bash
source /opt/ros/jazzy/setup.bash
ros2 topic pub --once /pursuit_demo/clicked_point geometry_msgs/msg/PointStamped \
  "{header: {frame_id: map}, point: {x: 6.0, y: 0.0, z: 0.0}}"
```

观察导航目标、模拟丢失和重新识别。

```bash
ros2 topic echo /pursuit_demo/goal_pose --once
ros2 param set /pursuit_demo tracking false
ros2 param set /pursuit_demo tracking true
```

#### 接入外部输入

`ros2 launch cod_behavior decision.launch.py mode:=pursuit` 会使用原始话题，向 `/goal_pose` 发布目标。不要和独立演示同时启动。

`mode:=pursuit` 默认先读取 [cod_pose_front.yaml](COD_Behavior/config/cod_pose_front.yaml) 中的点位，再加载 [pursuit.yaml](COD_Behavior/config/pursuit.yaml) 指定开发树和追击参数。将 `pursuit.enabled` 改为 `false` 并重启可关闭开发树中的追击分支。追击不读取串口的 `is_attack`。

| ROS 话题 | 类型 | 约定 |
|---|---|---|
| `/tracker/target` | `auto_aim_interfaces/msg/Target` | 视觉提供 `tracking=true`、测量时间、坐标系和目标中心坐标（米）。默认超时 0.3 秒 |
| `/global_costmap/costmap` | `nav_msgs/msg/OccupancyGrid` | Nav2 完整地图，使用 `map` 坐标系、轴对齐栅格、Reliable 和 Transient Local |
| `/global_costmap/costmap_updates` | `map_msgs/msg/OccupancyGridUpdate` | 在完整地图上合并增量。完整地图和增量均未刷新超过 2 秒时退出追击 |
| `/goal_pose` | `geometry_msgs/msg/PoseStamped` | 同一追击分支每 200 ms 最多发布一次，换分支时立即发布 |
| `/debug_attack_pose` | `visualization_msgs/msg/MarkerArray` | 启用 `CalculateAttackPose.visualize` 后，在 RViz 中以 `map` 为固定坐标系查看候选点和绿色选中点 |

视觉、TF、导航和决策要使用同一时钟。TF 需要提供测量时刻的目标坐标系到 `map` 的变换，以及当前 `map` 到 `base_link` 的变换。原有的视觉演示只输出 PointStamped，无法代替跟踪器。工作空间已包含 PB 的 `auto_aim_interfaces`，不要在同一工作空间重复放入同名包。

[CalculateAttackPose](COD_Behavior/src/pursuit/attack_pose_planner.cpp) 沿用 PB 的圆周采样。默认半径 0.5 m、36 个点，保留代价在 0～50 的点，选择离本车最近的一个。只检查目标栅格，路径可达性与避障由 Nav2 处理。失跟、超时、TF 异常或无可选点时让出追击。如果上一条指令来自追击，退出追击或串口超时时会发布一次车身坐标系原点目标，随后等待新目标。话题发布无法确认 Nav2 已接管，也不提供 Action 取消回执。

在仓库根目录运行以下命令，验证决策算法、安装后的巡逻与追击树、模拟发送器。集成测试使用独立的 ROS 域和临时话题，无需串口、相机或 Nav2。请先关闭占用 Groot2 端口 5555 的决策进程。

```bash
source /opt/ros/jazzy/setup.bash
colcon build \
  --packages-up-to cod_behavior cod_mock --symlink-install --executor sequential \
  --cmake-args -DBUILD_TESTING=ON
colcon test \
  --packages-select cod_behavior cod_mock --return-code-on-test-failure
```

### 导航点位配置

根据启动入口，编辑 [cod_pose_front.yaml](COD_Behavior/config/cod_pose_front.yaml) 或 [test_pose.yaml](COD_Behavior/config/test_pose.yaml) 中的 `nav_pose`。以下为配置示例。

```yaml
cod_behavior:
  ros__parameters:
    cod_bt_path: "trees/singlenav_attack_front_tree.xml"  # 行为树文件路径
    nav_pose:
      home:                    #补给区位置坐标
        frame_id: "map"
        position: { x: 0.0, y: 0.0, z: 0.0 }
        orientation: { w: 1.0 }
      main:                    #中心增益点位置坐标（可根据实际场地更改）
        frame_id: "map"
        position: { x: 4.0, y: -3.4, z: 0.0 }
        orientation: { w: 1.0 }
```

### 多点导航航点文件

[patrol.csv](COD_Behavior/config/waypoints/patrol.csv) 和 [preload_patrol.csv](COD_Behavior/config/waypoints/preload_patrol.csv) 随包安装，沿用原巡逻树的两条路线。`zone_status` 为假时优先使用前者，为真时使用后者。[main.csv](COD_Behavior/config/waypoints/main.csv) 和 [home.csv](COD_Behavior/config/waypoints/home.csv) 是格式示例。

切换场地时，复制 `COD_Behavior/config/cod_pose_front.yaml`，在 `cod_behavior.ros__parameters` 下修改 `patrol_file` 和 `preload_patrol_file`。包外路线请使用绝对路径。可用 `params_file` 替换基础参数文件。追击模式会在该文件之上加载 `pursuit.yaml`。

```bash
ros2 launch cod_behavior decision.launch.py params_file:=/path/to/field.yaml
```

CSV 可在第 10 列指定到达后的等待秒数，缺省为 0。

```csv
id,pose_x,pose_y,pose_z,rot_x,rot_y,rot_z,rot_w,command,
0,0.317783,-3.43582,0,0,0,0,1,
1,2.0,-1.0,0,0,0,0,1,
```

### 行为树 XML

默认模式 `mode:=patrol` 和测试模式 `mode:=test` 使用巡逻树 [singlenav_attack_front_tree.xml](COD_Behavior/trees/singlenav_attack_front_tree.xml)，不加载追击分支。追击模式 `mode:=pursuit` 和独立演示使用 [pursuit_tree.xml](COD_Behavior/trees/pursuit_tree.xml)。请在 Groot2 中打开对应的 XML。目录中的 [test.xml](COD_Behavior/trees/examples/test.xml) 是单独保留的另一棵树。

[巡逻工程](Project.btproj) 和 [追击工程](COD_Behavior/trees/cod_bt.btproj) 分别引用对应的 XML。历史示例在 [trees/examples](COD_Behavior/trees/examples) 下。其中 `multiplenav_basic.xml` 需要通过 `rmul26_file` 参数指定现场的多点路线，仓库不提供该路线。

## 部署

### 1. 目标机器编译部署

```bash
# 在目标机器（如 NUC / Jetson）上克隆并编译
cd ~/ros2_ws/src
git clone https://gitee.com/codnavgation/cod_-rm2026_-behavior-tree.git -b test1 #用于当前备赛调试，最终比赛用的是master分支
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```
### 2. 检查运行状态

```bash
# 查看服务状态
sudo systemctl status cod-behavior.service

# 查看日志
journalctl -u cod-behavior.service -f
```

## License

`BehaviorTree.ROS2` 以源码形式随仓库维护，包含本地话题发布节流修改。各包的授权信息见相应的许可证文件与源文件声明。

追击节点移植自 `pb2025_sentry_behavior`（d111b63，Apache-2.0），保留了原作者声明。消息包来自 `auto_aim_interfaces`（5eab0e0，MIT）。
