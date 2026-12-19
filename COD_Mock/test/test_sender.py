"""Exercise the installed interactive sender with actual ROS 2 subscribers."""
import os
from pathlib import Path
import pty
import subprocess
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from auto_aim_interfaces.msg import Target
from rclpy.qos import qos_profile_sensor_data
from rm_interfaces.msg import SerialReceiveData


def test_interactive_sender(tmp_path, monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "173")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.setenv("ROS_LOG_DIR", str(tmp_path))
    rclpy.init()
    node = rclpy.create_node("mock_check")
    judges, targets = [], []
    node.create_subscription(SerialReceiveData, "/pursuit_demo/SerialReceiveData", judges.append, 10)
    node.create_subscription(Target, "/pursuit_demo/tracker/target", targets.append,
                             qos_profile_sensor_data)
    sender = Path(get_package_prefix("cod_mock")) / "lib/cod_mock/sender"
    master, slave = pty.openpty()
    proc = subprocess.Popen([str(sender), "--demo"], stdin=slave)
    os.close(slave)

    def command(line):
        os.write(master, (line + "\n").encode())

    def wait_for(condition, timeout=5.0):
        deadline = time.monotonic() + timeout
        while not condition():
            assert proc.poll() is None, "Sender exited"
            assert time.monotonic() < deadline, "Timed out waiting for mock messages"
            rclpy.spin_once(node, timeout_sec=0.05)

    try:
        wait_for(lambda: judges and len(targets) >= 2)
        assert judges[-1].judge_system_data.hp == 400
        assert not targets[-1].tracking
        assert targets[-1].header.stamp != targets[-2].header.stamp
        assert node.count_publishers("/SerialReceiveData") == 0
        assert node.count_publishers("/tracker/target") == 0

        command("hp 100")
        flags = ("zone_status", "self_status", "is_defence", "is_attack", "is_recover")
        for flag in flags:
            command(f"{flag} on")
        command("frame_id base_link")
        command("target_id 7")
        command("target 6 -1 0.3 1.57")
        wait_for(lambda: targets[-1].tracking and judges[-1].judge_system_data.is_recover)
        judge = judges[-1].judge_system_data
        assert judge.hp == 100 and all(getattr(judge, key) for key in flags)
        target = targets[-1]
        assert target.header.frame_id == "base_link" and target.id == "7"
        assert (target.position.x, target.position.y, target.position.z, target.yaw) == (6, -1, .3, 1.57)

        command("hp -5")
        command("target 1 nan")
        command("lost")
        wait_for(lambda: not targets[-1].tracking)
        assert targets[-1].position == target.position
        assert judges[-1].judge_system_data.hp == 100

        # Allow queued frames to drain, then check that the other stream keeps running.
        for name, paused, running in (("vision", targets, judges), ("referee", judges, targets)):
            command(name + " off")
            count = len(running)
            wait_for(lambda: len(running) >= count + 4)
            frozen = len(paused)
            wait_for(lambda: len(running) >= count + 10)
            assert len(paused) == frozen
            command(name + " on")
            wait_for(lambda: len(paused) > frozen)

        command("reset")
        wait_for(lambda: judges[-1].judge_system_data.hp == 400 and targets[-1].id == "3")
        assert not targets[-1].tracking
        command("quit")
        assert proc.wait(timeout=3) == 0
    finally:
        if proc.poll() is None:
            proc.terminate()
            proc.wait(timeout=3)
        os.close(master)
        node.destroy_node()
        rclpy.shutdown()
