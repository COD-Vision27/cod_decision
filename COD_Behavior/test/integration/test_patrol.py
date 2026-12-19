"""Exercise the installed patrol trees in an isolated ROS graph, without a robot."""
import csv
import os
from pathlib import Path
import subprocess
import time

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped
import pytest
import rclpy
from rm_interfaces.msg import SerialCommand, SerialReceiveData


def first_point(path):
    with path.open() as stream:
        row = next(csv.DictReader(stream))
        return float(row["pose_x"]), float(row["pose_y"])


@pytest.mark.parametrize("override", [False, True])
def test_patrol(tmp_path, monkeypatch, override):
    monkeypatch.setenv("ROS_DOMAIN_ID", "173")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path / "roslog"))
    prefix = Path(get_package_prefix("cod_behavior"))
    share = prefix / "share/cod_behavior"
    config = "test_pose.yaml" if override else "cod_pose_front.yaml"
    cmd = [str(prefix / "lib/cod_behavior/tree_1"), "--ros-args",
           "--params-file", str(share / "config" / config),
           "-p", "serial_send_enabled:=true", "-p", "serial_command1:=17"]
    route = share / "config/waypoints/patrol.csv"
    if override:
        route = tmp_path / "custom.csv"
        route.write_text("id,pose_x,pose_y,pose_z,rx,ry,rz,rw\n0,9,8,0,0,0,0,1\n")
        cmd += ["-p", f"patrol_file:={route}", "-p", "cod_bt_path:=COD_Behavior/cod_bt/test.xml"]

    remaps = []
    for topic in ("goal_pose", "SerialReceiveData", "SerialCommand", "tf", "tf_static"):
        remaps += ["-r", f"/{topic}:=/patrol_test_{os.getpid()}/{topic}"]
    rclpy.init(args=["--ros-args", *remaps])
    node = rclpy.create_node("patrol_test")
    goals, commands = [], []
    node.create_subscription(PoseStamped, "/goal_pose", goals.append, 10)
    node.create_subscription(SerialCommand, "/SerialCommand", commands.append, 10)
    serial = node.create_publisher(SerialReceiveData, "/SerialReceiveData", 10)
    status = SerialReceiveData()
    status.judge_system_data.hp = 400.0
    log_path = tmp_path / "tree.log"

    def wait_for(predicate, timeout=4, send=True):
        deadline = time.monotonic() + timeout
        while not predicate():
            assert proc.poll() is None, log_path.read_text()[-2000:]
            assert time.monotonic() < deadline, log_path.read_text()[-2000:]
            if send:
                serial.publish(status)
            rclpy.spin_once(node, timeout_sec=0.04)

    def expect_goal(point):
        goals.clear()
        wait_for(lambda: goals and (goals[-1].pose.position.x, goals[-1].pose.position.y) == point)
        assert goals[-1].header.frame_id == "map"

    with log_path.open("w") as log:
        proc = subprocess.Popen(cmd + remaps, cwd=tmp_path, stdout=log, stderr=subprocess.STDOUT)
        try:
            # The main tree waits 10 s before the first referee tick.
            wait_for(lambda: commands and commands[-1].command1 == 17, timeout=17, send=False)
            expect_goal(first_point(route))
            status.judge_system_data.zone_status = True
            expect_goal(first_point(share / "config/waypoints/preload_patrol.csv"))
            status.judge_system_data.hp = 100.0
            expect_goal((0.0, 0.0))
            status.judge_system_data.hp = 350.0
            status.judge_system_data.zone_status = False
            expect_goal(first_point(route))
        finally:
            proc.terminate()
            proc.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()
