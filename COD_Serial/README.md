# ROS 2 串口通信

`cod_serial` 的入口为 [src/cod_serial.cpp](src/cod_serial.cpp)。默认串口参数为 `serial_port=/dev/ttyACM0` 和 `baud_rate=115200`。

| 方向 | ROS 话题 | 消息类型 |
|---|---|---|
| 发布 | `SerialReceiveData` | `rm_interfaces/msg/SerialReceiveData` |
| 订阅 | `/SerialCommand` | `rm_interfaces/msg/SerialCommand` |

`SerialReceiveData` 是相对话题名，随节点命名空间变化。`/SerialCommand` 是绝对话题名。命令字段和使用说明见 [SERIAL_COMMAND.md](SERIAL_COMMAND.md)。

## 历史问题

旧版曾记录过上位机未及时接收数据时，持续上行的数据导致串口发送阻塞。当前版本在实机上的表现仍需验证。
