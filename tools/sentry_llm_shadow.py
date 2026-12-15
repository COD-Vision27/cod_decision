"""Read ROS 2 telemetry and log local model decisions without commanding Nav2."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rm_interfaces.msg import SerialReceiveData
import yaml


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def goal_name(msg, poses):
    p = msg.pose.position
    for name, pose in poses.items():
        q = pose["position"]
        if msg.header.frame_id == pose["frame_id"] and math.hypot(p.x - q["x"], p.y - q["y"]) <= 0.10:
            return name
    return "unknown"


def signature(state):
    hp, maximum = state["hp"], state["max_hp"]
    if hp is None or hp <= 0:
        band = "inactive"
    elif hp < maximum * .30:
        band = "low"
    elif hp > maximum * .75:
        band = "high"
    else:
        band = "middle"
    return (state["telemetry_valid"], band, state["current_goal"], state["navigation_state"])


class SentryShadow(Node):
    def __init__(self, *, max_hp, poses, infer, actions, rule, log, serial_test=False):
        super().__init__("sentry_llm_shadow")
        self.max_hp, self.poses, self.infer, self.actions, self.rule, self.log = max_hp, poses, infer, actions, rule, log
        self.hp = self.received_at = None
        self.source = "ros2-serial-test" if serial_test else "ros2-shadow"
        self.goal, self.nav_state = ("none", "idle") if serial_test else ("unknown", "unknown")
        self.goal_stamp = 0
        self.action_id = self.distance = self.progress_at = self.feedback_at = None
        self.last_signature = self.pending = None
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.create_subscription(SerialReceiveData, "/SerialReceiveData", self.on_serial, 10)
        if not serial_test:
            status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                    reliability=ReliabilityPolicy.RELIABLE)
            self.create_subscription(PoseStamped, "/goal_pose", self.on_goal, 10)
            self.create_subscription(GoalStatusArray, "/navigate_to_pose/_action/status", self.on_status, status_qos)
            self.create_subscription(NavigateToPose.Impl.FeedbackMessage, "/navigate_to_pose/_action/feedback",
                                     self.on_feedback, 10)
        self.create_timer(.1, self.tick)
        self.get_logger().info(f"Mode: {self.source}")

    def on_serial(self, msg):
        hp = msg.judge_system_data.hp
        if not math.isfinite(hp):
            self.hp = None
        elif hp.is_integer():
            self.hp = int(hp)
        else:
            self.hp = hp
        self.received_at = time.monotonic()

    def on_goal(self, msg):
        name = goal_name(msg, self.poses)
        if name != self.goal:
            self.goal, self.nav_state, self.goal_stamp = name, "unknown", stamp_ns(msg.header.stamp)
            self.action_id = self.distance = self.progress_at = self.feedback_at = None

    def on_status(self, msg):
        if self.goal == "unknown":
            return
        current = [item for item in msg.status_list if stamp_ns(item.goal_info.stamp) >= self.goal_stamp]
        if not current:
            return
        item = max(current, key=lambda s: stamp_ns(s.goal_info.stamp))
        identity = bytes(item.goal_info.goal_id.uuid)
        if self.action_id != identity:
            self.action_id, self.distance, self.progress_at, self.feedback_at = identity, None, None, None
            self.nav_state = "unknown"
        if item.status == GoalStatus.STATUS_SUCCEEDED:
            self.nav_state = "arrived"
        elif item.status == GoalStatus.STATUS_EXECUTING:
            if self.nav_state != "blocked":
                self.nav_state = "moving"
        else:
            self.nav_state = "unknown"

    def on_feedback(self, msg):
        if bytes(msg.goal_id.uuid) != self.action_id or self.nav_state not in ("moving", "blocked"):
            return
        distance = msg.feedback.distance_remaining
        if not math.isfinite(distance) or distance < 0:
            return
        now = time.monotonic()
        self.feedback_at = now
        if self.distance is None or self.distance - distance >= .20 or distance <= .20:
            self.distance, self.progress_at, self.nav_state = distance, now, "moving"
        elif now - self.progress_at >= 4.0:
            self.nav_state = "blocked"

    def snapshot(self, now):
        valid = (self.hp is not None and 0 <= self.hp <= self.max_hp and
                 now - self.received_at <= 1.0)
        nav_state = self.nav_state
        if nav_state in ("moving", "blocked") and (self.feedback_at is None or now - self.feedback_at > 1.0):
            nav_state = "unknown"
        return {"hp": self.hp, "max_hp": self.max_hp, "telemetry_valid": valid,
                "current_goal": self.goal, "navigation_state": nav_state}

    def write(self, row):
        self.log.write(json.dumps({"source": self.source, "logged_at_unix_s": time.time(), **row},
                                  ensure_ascii=False) + "\n")
        self.log.flush()
        self.get_logger().info(
            f"state={row['state']}  model={row.get('suggestion')}  rule={row.get('rule_action')}"
        )

    def tick(self):
        now = time.monotonic()
        state = self.snapshot(now)
        key = signature(state)
        if self.pending is not None:
            future, sent, started = self.pending
            if not future.done():
                return
            self.pending = None
            raw = error = suggestion = None
            try:
                raw = future.result()
                result = json.loads(raw)
                action = result.get("action") if isinstance(result, dict) and set(result) == {"action"} else None
                suggestion = action if isinstance(action, str) and action in self.actions else None
            except Exception as failure:
                error = str(failure)
            self.write({"state": sent, "rule_action": self.rule(sent), "suggestion": suggestion,
                        "raw": raw, "error": error, "decision_ms": (now - started) * 1000,
                        "state_changed_during_inference": signature(sent) != key})

        if key == self.last_signature:
            return
        self.last_signature = key
        if not state["telemetry_valid"] or state["hp"] <= 0:
            self.write({"state": state, "rule_action": "hold_position", "skip": "invalid_or_inactive_hp"})
        elif "unknown" in (state["current_goal"], state["navigation_state"]):
            self.write({"state": state, "skip": "navigation_state_unknown"})
        else:
            self.pending = self.worker.submit(self.infer, state), state, now


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("base", "adapter", "log"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    parser.add_argument("--pose-config", type=Path)
    parser.add_argument("--serial-test", action="store_true",
                        help="Listen only to mock serial messages and assume an idle robot without a goal")
    parser.add_argument("--max-hp", type=int, required=True)
    args = parser.parse_args()
    if args.max_hp <= 0:
        parser.error("--max-hp must be the robot's positive full HP")
    from evaluate_sentry_llm_nav import load_decider
    from train_sentry_llm import ACTIONS, label

    poses = {}
    if not args.serial_test:
        if args.pose_config is None:
            parser.error("--pose-config is required outside --serial-test")
        raw = yaml.safe_load(args.pose_config.read_text())["cod_behavior"]["ros__parameters"]["nav_pose"]
        poses = {"central": raw["main"], "supply": raw["home"]}
    infer = load_decider(args.base, args.adapter)
    args.log.parent.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = None
    try:
        with args.log.open("a", encoding="utf-8") as log:
            node = SentryShadow(max_hp=args.max_hp, poses=poses, infer=infer,
                                actions=ACTIONS, rule=label, log=log, serial_test=args.serial_test)
            rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.worker.shutdown(cancel_futures=True)
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
