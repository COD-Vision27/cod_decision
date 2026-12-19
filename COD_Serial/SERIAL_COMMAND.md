# 向下位机发送三个整数

数据流：行为树黑板 → `WriteToBlackboard` 输入端口 → `/SerialCommand` 话题 → `cod_serial` 订阅回调 → 串口字节帧。

[SerialCommand.msg](../rm_interfaces/msg/SerialCommand.msg) 定义了三个 `uint8` 字段 `command1`、`command2` 和 `command3`，取值范围均为 0～255。生成的 C++ 消息类型为 `rm_interfaces::msg::SerialCommand`。

## 下位机协议

串口默认 `/dev/ttyACM0`、115200、8N1。上位机到下位机使用用户确认的独立 6 字节帧：

| 字节偏移 | 内容 |
| --- | --- |
| 0–1 | 固定帧头 `AA 55` |
| 2 | `command1`，无符号 8 位整数 |
| 3 | `command2`，无符号 8 位整数 |
| 4 | `command3`，无符号 8 位整数 |
| 5 | 前 5 字节（包含帧头）的累加和，取低 8 位 |

没有额外帧尾。例：`1, 2, 3` 编码为：

```text
AA 55 01 02 03 05
```

下位机需要缓存串口字节、寻找帧头、收齐 6 字节、验证校验和，再分别读取三个单字节整数；一次硬件接收中断不一定恰好收到一整帧。不要直接把 ROS2 的内存布局或 C++ 结构体当作串口协议。

该协议没有应答、序号或自动重发确认。上位机写入成功只代表字节交给了串口驱动，不能证明下位机已经执行。三个字段的业务含义由上下位机双方约定。

## 黑板和发布时机

`COD_Behavior/src/runtime/blackboard.cpp` 启动时用以下 ROS2 参数初始化黑板：

| ROS2 参数 / 黑板键 | 默认值 | 节点输入端口 |
| --- | --- | --- |
| `serial_send_enabled` | `false` | `send_enabled` |
| `serial_command1` | `0` | `command1` |
| `serial_command2` | `0` | `command2` |
| `serial_command3` | `0` | `command3` |

三个参数均必须为 0～255；越界会报错，不会按低 8 位截断。黑板和节点端口使用 C++ `uint8_t`，ROS2 参数本身仍是整数类型。

参数只在启动时复制到黑板。运行中 `ros2 param set` 不会自动更新黑板；后续行为树动作应修改同名黑板键，或者通过端口输出写入它们。

```xml
<WriteToBlackboard send_enabled="{serial_send_enabled}"
                  command1="{serial_command1}"
                  command2="{serial_command2}"
                  command3="{serial_command3}"
                  Data_valid="{serial_data_valid}"
                  Hp="{hp}"
                  Zone_status="{zone_status}"
                  Is_defence="{is_defence}"
                  Is_attack="{is_attack}"
                  Self_status="{self_status}"
                  Is_recover="{is_recover}"/>
```

启用后，节点每次被 tick 就发布当前三个值，订阅端每次收到消息就发送一帧，适合重复发送当前状态命令。不是“只发送一次”的事件协议。主循环含 10ms 休眠，但实际频率还取决于其他回调和树执行时间。队列深度 1 用于保留较新的命令，不提供应用层应答。

发布发生在接收数据有效性判断之前，因此下位机尚未发回数据也可以发送。`WriteToBlackboard` 的返回状态继续反映接收数据是否有效；发送操作成功不代表这个节点必定返回 `SUCCESS`。发送开关设为 false 只停止后续发布，不会自动发送停车命令、清空已排队消息或取消下位机此前动作。

[当前接收代码](src/cod_serial.cpp) 通过 `FIONREAD` 检查可读数据量。少于 `sizeof(package)`（当前为 44 字节）时暂不读取。这个数值描述上位机代码的读取条件，实机协议仍需与下位机核对。接收器在混入杂字节后可能无法可靠地重新同步。

发送端处理短写、`EINTR` 和 `EAGAIN`。单帧等待上限为 100 ms，失败后记录错误并关闭串口，后续回调可重开。

## 编译和试用

以下命令在项目根目录运行：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select rm_interfaces cod_serial cod_behavior
source install/setup.bash
```

终端一启动串口节点，设备可通过参数修改：

```bash
ros2 run cod_serial cod_serial --ros-args -p serial_port:=/dev/ttyACM0 -p baud_rate:=115200
```

独立的串口示例树已移除。仅测试串口订阅端时，可在另一个加载了同一工作空间环境的终端直接发布消息，无需启动行为树。

```bash
ros2 topic pub --once /SerialCommand rm_interfaces/msg/SerialCommand \
  '{command1: 1, command2: 2, command3: 3}'
```

观察 ROS2 消息可使用 `ros2 topic echo /SerialCommand`。启动已有决策树时，需要让执行路径到达 `WriteToBlackboard`；若前置导航动作尚未结束，该节点不会自动发布。


## 从旧版 15 字节切换

本版本下行帧为 6 字节。电脑和下位机必须同时切换；下位机仍按 15 字节收包时不能解析新版。
每个值只有 1 字节，不涉及多字节端序。状态上行的读取条件见前文的串口接收说明。
ROS2 消息类型也由 int32 改为 uint8，需要重新编译三个包并重启相关发布者、订阅者，各终端重新加载 install/setup.bash。

行为树动作运行中修改黑板的写法：

```cpp
auto bb = config().blackboard;
bb->set<uint8_t>("serial_command1", uint8_t{10});
bb->set<uint8_t>("serial_command2", uint8_t{20});
bb->set<uint8_t>("serial_command3", uint8_t{30});
```

若数值来自较宽的整数或计算结果，应先验证 0～255，再转换为 uint8_t，避免在转换时丢失高位。不要直接把 -1 或 256 赋给 uint8_t。
