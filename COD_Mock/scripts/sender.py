#!/usr/bin/env python3
"""Interactive ROS 2 input simulator for COD behavior trees."""
import argparse
import math
import select
import sys

import rclpy
from auto_aim_interfaces.msg import Target
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from rm_interfaces.msg import JudgeSystemData, SerialReceiveData


JUDGE = dict(hp=400.0, zone_status=False, self_status=False, is_defence=False,
             is_attack=False, is_recover=False)
VISION = dict(tracking=False, target_id="3", frame_id="map", x=6.0, y=0.0, z=0.0,
              yaw=0.0, vx=0.0, vy=0.0, vz=0.0, v_yaw=0.0, armors_num=4,
              radius_1=0.0, radius_2=0.0, dz=0.0)
DEFAULTS = dict(referee=True, vision=True, **JUDGE, **VISION)
HELP = """输入命令后按回车。两路消息持续以 20 Hz 发送。
  hp 100 / hp 400             修改血量
  zone_status on              设置区域标志，其他裁判字段同理
  target 6 0 [z [yaw]]        指定目标并设为跟踪中，单位米、弧度
  frame_id map / target_id 3  设置坐标系或目标编号
  lost / tracking on          模拟失跟 / 恢复跟踪
  referee off / referee on    暂停 / 恢复裁判消息
  vision off / vision on      暂停 / 恢复视觉消息
  show / reset / help / quit  查看所有字段 / 重置 / 帮助 / 退出
也可用“字段名 值”单独修改 show 列出的任一字段。"""


def parse_command(line):
    words = line.split()
    key, args = words[0], words[1:]
    if key == "reset" and not args:
        return DEFAULTS
    if key == "lost" and not args:
        return {"tracking": False}
    if key == "target" and 2 <= len(args) <= 4:
        values = [float(v) for v in args]
        values.extend([0.0] * (4 - len(values)))
        return dict(zip(("x", "y", "z", "yaw"), values), tracking=True)
    if key not in DEFAULTS or len(args) != 1:
        raise ValueError("命令或参数数量有误，输入 help 查看用法")
    value = args[0]
    kind = type(DEFAULTS[key])
    if kind is bool:
        if value.lower() not in ("true", "on", "1", "false", "off", "0"):
            raise ValueError("开关请用 on/off、true/false 或 1/0")
        return {key: value.lower() in ("true", "on", "1")}
    return {key: kind(value)}


def validate(parameters):
    for param in parameters:
        name, value = param.name, param.value
        if name not in DEFAULTS:
            continue
        if type(value) is not type(DEFAULTS[name]):
            return SetParametersResult(successful=False, reason=f"{name} 类型错误")
        if isinstance(value, float) and not math.isfinite(value):
            return SetParametersResult(successful=False, reason=f"{name} 必须是有限值")
        if name == "hp" and not 0 <= value <= 3.402823466e38:
            return SetParametersResult(successful=False, reason="hp 超出非负 float32 范围")
        if name == "armors_num" and not 0 <= value <= 2147483647:
            return SetParametersResult(successful=False, reason="armors_num 超出非负 int32 范围")
        if name in ("target_id", "frame_id") and not value.strip():
            return SetParametersResult(successful=False, reason=f"{name} 不能为空")
        if name == "frame_id" and (value.startswith("/") or any(c.isspace() for c in value)):
            return SetParametersResult(successful=False, reason="坐标系不能以 / 开头或包含空格")
    return SetParametersResult(successful=True)


class Sender(Node):
    def __init__(self, demo=False):
        super().__init__("cod_mock", namespace="/pursuit_demo" if demo else "/")
        self.declare_parameters("", list(DEFAULTS.items()))
        check = validate(self.get_parameters(list(DEFAULTS)))
        if not check.successful:
            raise ValueError(check.reason)
        self.add_on_set_parameters_callback(validate)
        # 相对话题支持命名空间和 ROS 重映射。无需连接串口或相机。
        self.judge_pub = self.create_publisher(SerialReceiveData, "SerialReceiveData", 10)
        self.target_pub = self.create_publisher(Target, "tracker/target", qos_profile_sensor_data)
        self.create_timer(0.05, self.publish_inputs)

    def values(self, fields):
        return {key: self.get_parameter(key).value for key in fields}

    def publish_inputs(self):
        if self.get_parameter("referee").value:
            data = JudgeSystemData(**self.values(JUDGE))
            self.judge_pub.publish(SerialReceiveData(judge_system_data=data))
        if self.get_parameter("vision").value:
            state = self.values(VISION)
            target = Target()
            target.header.frame_id = state.pop("frame_id")
            target.header.stamp = self.get_clock().now().to_msg()
            target.id = state.pop("target_id")
            for axis in ("x", "y", "z"):
                setattr(target.position, axis, state.pop(axis))
                setattr(target.velocity, axis, state.pop("v" + axis))
            for name, value in state.items():
                setattr(target, name, value)
            self.target_pub.publish(target)

    def show(self):
        for name, fields in (("referee", JUDGE), ("vision", VISION)):
            enabled = "on" if self.get_parameter(name).value else "off"
            print(f"{name}={enabled}", *(f"{k}={v}" for k, v in self.values(fields).items()))

    def command(self, line):
        if line == "help":
            print(HELP)
        elif line == "show":
            self.show()
        elif line:
            try:
                changes = parse_command(line)
                params = [Parameter(k, value=v) for k, v in changes.items()]
                result = self.set_parameters_atomically(params)
                if not result.successful:
                    raise ValueError(result.reason)
                print("已设置", *(f"{k}={v}" for k, v in changes.items()))
            except (ValueError, OverflowError) as exc:
                print(f"未修改：{exc}")


def main():
    parser = argparse.ArgumentParser(description="COD 裁判和视觉消息模拟器")
    parser.add_argument("--demo", action="store_true", help="使用 /pursuit_demo 隔离话题")
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    rclpy.init()
    node = Sender(args.demo)
    try:
        print("裁判话题", node.judge_pub.topic_name, "视觉话题", node.target_pub.topic_name)
        print("节点", node.get_fully_qualified_name())
        node.show()
        if not sys.stdin.isatty():
            rclpy.spin(node)
            return
        print(HELP)
        print("mock> ", end="", flush=True)
        # 只在终端有完整输入行时读取，等待键盘期间继续处理计时器和 ROS 参数。
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.03)
            if select.select([sys.stdin], [], [], 0)[0]:
                line = sys.stdin.readline()
                if not line or line.strip() in ("quit", "exit"):
                    break
                node.command(line.strip())
                print("mock> ", end="", flush=True)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
