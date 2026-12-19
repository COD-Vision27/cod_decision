"""Run the pursuit BT against local ROS publishers, with no Nav2 or serial hardware."""
import math
import os
from pathlib import Path
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from auto_aim_interfaces.msg import Target
from geometry_msgs.msg import PoseStamped, TransformStamped
from map_msgs.msg import OccupancyGridUpdate
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rm_interfaces.msg import SerialReceiveData
from tf2_ros import StaticTransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray


def test_pursuit(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "172")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "roslog"))
    prefix = Path(get_package_prefix("cod_behavior"))
    package = prefix / "share/cod_behavior"
    cmd = [str(prefix / "lib/cod_behavior/tree_1"), "--ros-args",
           "--params-file", str(package / "config/cod_pose_front.yaml"),
           "--params-file", str(package / "config/pursuit.yaml"),
           "-p", "pursuit.costmap_timeout:=1.0"]
    # Remap the test graph even if another machine uses the same ROS domain.
    topics = ["goal_pose", "tracker/target", "global_costmap/costmap",
              "global_costmap/costmap_updates", "SerialReceiveData", "SerialCommand",
              "tf", "tf_static", "debug_attack_pose"]
    remaps = []
    for topic in topics:
        remaps.extend(["-r", f"/{topic}:=/pursuit_test_{os.getpid()}/{topic}"])
    rclpy.init(args=["--ros-args", *remaps])
    node = rclpy.create_node("pursuit_test")
    goals, markers = [], []
    node.create_subscription(PoseStamped, "/goal_pose", goals.append, 10)
    node.create_subscription(MarkerArray, "/debug_attack_pose", markers.append, 10)
    serial = node.create_publisher(SerialReceiveData, "/SerialReceiveData", 10)
    tracker = node.create_publisher(Target, "/tracker/target", qos_profile_sensor_data)
    full = node.create_publisher(OccupancyGrid, "/global_costmap/costmap",
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    updates = node.create_publisher(OccupancyGridUpdate, "/global_costmap/costmap_updates", 10)
    tf = StaticTransformBroadcaster(node)
    transform = TransformStamped(child_frame_id="base_link")
    transform.header.frame_id = "map"
    transform.header.stamp = node.get_clock().now().to_msg()
    transform.transform.translation.x = 1.0
    transform.transform.rotation.w = 1.0
    tf.sendTransform(transform)

    status = SerialReceiveData()
    status.judge_system_data.hp = 400.0
    target = Target(tracking=True, id="3")
    target.header.frame_id = "base_link"
    target.position.x = 5.0
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.info.width = grid.info.height = 100
    grid.info.resolution = 0.1
    # Center the target and the north candidate in their 10 cm cells.
    grid.info.origin.position.x = -0.05
    grid.info.origin.position.y = -5.05
    grid.info.origin.orientation.w = 1.0
    grid.data = [0] * 10000
    block = OccupancyGridUpdate(x=30, y=20, width=60, height=60, data=[100] * 3600)
    block.header.frame_id = "map"

    def expect(x=None, y=None, *, send_target=True, send_map=True, update=None, stale=False,
               send_serial=True, frame="map", timeout=3.0, best_action=None):
        goals.clear()
        markers.clear()
        limit = time.monotonic() + timeout
        while time.monotonic() < limit:
            assert proc.poll() is None, log_path.read_text()[-2000:]
            if send_serial:
                serial.publish(status)
            stamp = node.get_clock().now().to_msg()
            if send_map:
                grid.header.stamp = stamp
                full.publish(grid)
            if update is not None:
                update.header.stamp = stamp
                updates.publish(update)
            if send_target:
                target.header.stamp = stamp
                if stale:
                    target.header.stamp.sec -= 5
                tracker.publish(target)
            rclpy.spin_once(node, timeout_sec=0.03)
            if x is None:
                assert not goals, f"Unexpected goal while idle: {goals[-1]}"
            elif goals:
                p = goals[-1].pose.position
                if goals[-1].header.frame_id == frame and math.hypot(p.x - x, p.y - y) < 1e-4:
                    if best_action is None:
                        return
                    if markers and any(m.ns == "best" and m.action == best_action
                                       for m in markers[-1].markers):
                        return
        if x is None:
            return
        raise AssertionError(f"Missing goal {(x, y)}. {log_path.read_text()[-1500:]}")

    log_path = tmp_path / "tree.log"
    with log_path.open("w") as log:
        proc = subprocess.Popen(cmd + remaps, stdout=log, stderr=subprocess.STDOUT)
        try:
            # No initial navigation goal, even after the serial input becomes valid.
            deadline = time.monotonic() + 5
            while not all(pub.get_subscription_count() for pub in (serial, tracker, full, updates)):
                assert proc.poll() is None, log_path.read_text()[-2000:]
                assert time.monotonic() < deadline, "Missing ROS subscriptions"
                rclpy.spin_once(node, timeout_sec=0.05)
            expect(send_target=False, timeout=0.35)
            expect(5.5, 0)  # base_link at x=1, target at x=6, radius=0.5
            assert abs(goals[-1].pose.orientation.w - 1) < 1e-5
            target.position.x = 6.0
            expect(6.5, 0, best_action=Marker.ADD)
            assert len(markers[-1].markers) == 39
            by_ns = {m.ns: m for m in markers[-1].markers}
            enemy, circle = by_ns["enemy"], by_ns["range"]
            assert enemy.header.frame_id == circle.header.frame_id == "map"
            assert enemy.type == Marker.SPHERE and circle.type == Marker.LINE_STRIP
            center = enemy.pose.position
            assert (center.x, center.y) == (7.0, 0.0)
            assert len(circle.points) >= 37
            assert all(abs(math.hypot(p.x - center.x, p.y - center.y) - 0.5) < 1e-6
                       for p in circle.points)
            start, end = circle.points[0], circle.points[-1]
            assert math.hypot(start.x - end.x, start.y - end.y) < 1e-6
            # Only the candidate at (7, 0.5) is known and free.
            grid.data = [-1] * 10000
            grid.data[55 * 100 + 70] = 0
            expect(7, 0.5)
            assert abs(goals[-1].pose.orientation.z + math.sqrt(0.5)) < 1e-5
            grid.data = [0] * 10000
            expect(6.5, 0)
            # No feasible point. Keep the target and range but remove the old goal.
            expect(0, 0, frame="base_link", send_map=False, update=block, best_action=Marker.DELETE)
            assert {"enemy", "range"} <= {m.ns for m in markers[-1].markers if m.action == Marker.ADD}
            expect(6.5, 0)
            target.tracking = False  # ID remains populated
            expect(0, 0, frame="base_link", timeout=0.4)
            target.tracking = True
            expect(6.5, 0)
            expect(0, 0, frame="base_link", send_target=False)  # Tracker stopped
            expect(6.5, 0)
            expect(0, 0, frame="base_link", stale=True)  # Replayed old measurements
            expect(6.5, 0)
            expect(0, 0, frame="base_link", send_map=False)  # Full and incremental maps stopped
            expect(6.5, 0)
            target.header.frame_id = "missing_camera"
            expect(0, 0, frame="base_link")
            target.header.frame_id = "map"
            expect(5.5, 0)
            expect(0, 0, send_serial=False, frame="base_link")
            assert goals[-1].header.stamp.sec == 0
            target.header.frame_id = "base_link"
            expect(6.5, 0)
            status.judge_system_data.hp = 100.0
            expect(0, 0)
            status.judge_system_data.hp = 250.0
            expect(0, 0)  # Recovery remains active
            status.judge_system_data.hp = 350.0
            expect(6.5, 0)
            target.tracking = False
            expect(0, 0, frame="base_link")
            expect(timeout=0.5)  # Exactly one hold, no CSV patrol or repeated goals
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()
