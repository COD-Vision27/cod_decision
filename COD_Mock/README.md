# COD 决策消息模拟器

`cod_mock` 直接向决策节点发送 ROS 2 消息，无需串口和相机。启动后两路各以 20 Hz 发布。默认血量为 400，所有裁判标志为假，视觉处于未跟踪状态。输入命令后按回车，设置持续有效，直到下次修改或退出。

## 在隔离演示中调试追击

从仓库根目录打开两个终端。首次使用时先按下方说明编译。演示提供固定在原点的车身、空地图、TF 和追击树，所有模拟输入与导航目标都位于 `/pursuit_demo/` 下。

终端一启动决策和 RViz。无图形界面时可在命令末尾加 `rviz:=false`。

```bash
source install/setup.bash
ros2 launch cod_behavior demo.launch.py external_inputs:=true
```

终端二启动发送器。

```bash
source install/setup.bash
ros2 run cod_mock sender --demo
```

在 `mock>` 后逐行输入以下命令，观察绿色选中点、黄色导航箭头和追击树状态。默认攻击半径为 0.5 米。

| 命令 | 预期结果 |
|---|---|
| `target 6 0` | 目标固定在 (6, 0)，导航点为 (5.5, 0) |
| `target 0 5` | 目标移动到 (0, 5)，导航点为 (0, 4.5) |
| `hp 100` | 低血量抢占追击，导航回补给点 |
| `hp 400` | 完成回血，恢复追击 |
| `lost` | 持续发送失跟消息，退出追击并发一次原地目标 |
| `tracking on` | 在上次位置恢复跟踪 |
| `vision off` | 模拟视觉断流，默认超过 0.3 秒退出追击 |
| `vision on` | 恢复视觉消息，保留原跟踪状态 |
| `referee off` | 模拟裁判断流，默认超过 1 秒触发串口超时 |
| `referee on` | 恢复裁判消息 |

`external_inputs:=true` 会关闭原演示中的自动移动、鼠标点选和内置模拟裁判。要恢复原演示，退出模拟器并去掉该参数后重启演示。不要在原演示自动发送时再启动同话题的模拟器。

## 连接已运行的决策节点

需要对接普通决策话题时，先关闭对应话题的其他发送端。下列命令会影响同一 ROS 域内订阅这些话题的决策节点。发送器自身不发布导航或底盘命令。

```bash
source install/setup.bash
ros2 run cod_mock sender
```

| 默认话题 | 类型 | 内容 |
|---|---|---|
| `/SerialReceiveData` | `rm_interfaces/msg/SerialReceiveData` | 通过 `judge_system_data` 发送血量和 5 个布尔标志，Reliable |
| `/tracker/target` | `auto_aim_interfaces/msg/Target` | 每帧更新 ROS 时间戳，发送跟踪状态、编号、坐标系、位置和偏航等，SensorDataQoS |

追击树还需要外部提供 TF 和全局代价地图。使用仿真时钟时，传入 `--ros-args -p use_sim_time:=true`，保证时钟与决策和 TF 一致。

## 终端命令

| 输入 | 功能 |
|---|---|
| `hp 250` | 修改血量 |
| `zone_status on` | 设置区域状态。其他标志为 `self_status`、`is_defence`、`is_attack`、`is_recover` |
| `target 6 -1 0.3 1.57` | 一次设置 x、y、z（米）和 yaw（弧度），同时将 tracking 设为真。省略 z 或 yaw 时补 0 |
| `frame_id base_link` | 指定车身相对坐标。默认 `map`，切换时只换坐标系标识，不变换原数值 |
| `target_id 7` | 设置目标编号，默认 3 |
| `x 4.5`、`yaw 0.8` | 单独修改字段，也可设置 y、z、vx、vy、vz、v_yaw、armors_num、radius_1、radius_2、dz |
| `show`、`help`、`reset`、`quit` | 查看全部状态、帮助、恢复内置默认值、退出 |

布尔值支持 `on/off`、`true/false` 和 `1/0`。修改目标不会自动打开已暂停的视觉通道。速度字段只填入消息，不会自动改变位置。当前追击树主要使用 tracking、坐标、时间戳和坐标系，其他字段可用于测试后续策略。

## 脚本与参数

所有字段也可用 ROS 参数设置。没有交互式终端时，节点会持续发布并接受参数修改。普通节点名为 `/cod_mock`，隔离演示节点名为 `/pursuit_demo/cod_mock`。ROS 参数区分整数和浮点数，hp、坐标、偏航等请写成浮点数。

```bash
# 仅模拟裁判，关闭视觉发送
ros2 run cod_mock sender --ros-args -p vision:=false -p hp:=250.0

# 或仅模拟视觉，关闭裁判发送
ros2 run cod_mock sender --ros-args -p referee:=false -p tracking:=true -p x:=6.0 -p y:=-1.0

# 在另一终端修改已运行节点的参数
ros2 param set /cod_mock hp 100.0
ros2 param set /cod_mock zone_status true
```

## 编译与测试

在仓库根目录执行。仅编译发送器时，可从 `--packages-up-to` 后去掉 `cod_behavior`。

```bash
source /opt/ros/jazzy/setup.bash
colcon build \
  --symlink-install --executor sequential --packages-up-to cod_mock cod_behavior \
  --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test \
  --packages-select cod_mock --return-code-on-test-failure
```
