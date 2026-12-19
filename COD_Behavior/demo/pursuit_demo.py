#!/usr/bin/env python3
"""Simulate the inputs to the pursuit tree on private topics, without driving a robot."""
import math
import time

import rclpy
from auto_aim_interfaces.msg import Target
from geometry_msgs.msg import PointStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rm_interfaces.msg import SerialReceiveData


class PursuitDemo(Node):
    def __init__(self):
        super().__init__("pursuit_demo")
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.costmap = self.create_publisher(OccupancyGrid, "~/global_costmap/costmap", latched)
        self.grid = OccupancyGrid()
        self.grid.header.frame_id = "map"
        self.grid.info.resolution = 0.1
        self.grid.info.width = self.grid.info.height = 200
        self.grid.info.origin.position.x = self.grid.info.origin.position.y = -10.0
        self.grid.info.origin.orientation.w = 1.0
        self.grid.data = [0] * 40000
        self.create_timer(0.2, self.publish_grid)
        if self.declare_parameter("external_inputs", False).value:
            # 由外部模拟器独占裁判和跟踪话题，演示节点只提供空地图。
            return

        self.declare_parameter("tracking", True)
        self.serial = self.create_publisher(SerialReceiveData, "~/SerialReceiveData", 1)
        self.tracker = self.create_publisher(Target, "~/tracker/target", qos_profile_sensor_data)
        self.create_subscription(PointStamped, "~/clicked_point", self.on_click, 1)

        self.status = SerialReceiveData()
        self.status.judge_system_data.hp = 400.0
        self.target = Target(tracking=True, id="3")
        self.target.header.frame_id = "map"
        self.start = time.monotonic()
        self.manual_until = self.start
        self.create_timer(0.05, self.publish_target)

    def on_click(self, msg):
        if msg.header.frame_id == "map":
            self.target.position.x = msg.point.x
            self.target.position.y = msg.point.y
            self.manual_until = time.monotonic() + 5.0

    def publish_grid(self):
        self.grid.header.stamp = self.get_clock().now().to_msg()
        self.costmap.publish(self.grid)

    def publish_target(self):
        now = time.monotonic()
        if now >= self.manual_until:
            self.target.position.x = 4.5
            self.target.position.y = 2.0 * math.sin(0.6 * (now - self.start))
        self.target.header.stamp = self.get_clock().now().to_msg()
        self.target.tracking = self.get_parameter("tracking").value
        self.serial.publish(self.status)
        self.tracker.publish(self.target)


if __name__ == "__main__":
    rclpy.init()
    node = PursuitDemo()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
