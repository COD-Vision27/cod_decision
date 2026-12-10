"""Run an isolated PPO shadow regression against the existing mock serial publishers."""

import argparse
import io
import json
import math
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rm_interfaces.msg import SerialReceiveData

from sentry_serial_policy import (
    ACTIONS, DECISION_INTERVAL_S, FEATURES, SCHEMA, SERIAL_FLAGS, SERIAL_TIMEOUT_S,
    encode_serial, load_ppo,
)
from test_sentry_llm_serial import find_fixtures, isolated_serial_remap, run_case


# Reference for the fixtures only. An idle robot implements keep_target by waiting.
CASES = (
    ("test_1", 400, "go_central"),
    ("test_3", 40, "go_supply"),
    ("test_4", 200, "keep_target"),
)


def reference_action(hp):
    if hp < 120:
        return "go_supply"
    if hp > 300:
        return "go_central"
    return "keep_target"


class SerialPPOShadow(Node):
    def __init__(self, policy, log):
        super().__init__("sentry_ppo_shadow")
        self.policy, self.log = policy, log
        self.state = self.received_at = self.last_skip = None
        self.create_subscription(SerialReceiveData, "/SerialReceiveData", self.on_serial, 10)
        self.create_timer(DECISION_INTERVAL_S, self.tick)

    def on_serial(self, message):
        data = message.judge_system_data
        self.state = {
            "hp": data.hp if math.isfinite(data.hp) else None,
            **{name: getattr(data, name) for name in SERIAL_FLAGS},
        }
        self.received_at = time.monotonic()

    def write(self, **row):
        row = {"source": "ppo-mock-serial-shadow", "logged_at_unix_s": time.time(), "state": self.state, **row}
        self.log.write(json.dumps(row, allow_nan=False) + "\n")

    def skip(self, reason):
        if reason != self.last_skip:
            self.write(skip=reason)
            self.last_skip = reason

    def tick(self):
        if self.state is None:
            return
        started = time.monotonic()
        if started - self.received_at > SERIAL_TIMEOUT_S:
            self.skip("serial_stale")
            return
        hp = self.state["hp"]
        if hp is None or hp <= 0:
            self.skip("invalid_or_inactive_hp")
            return
        self.last_skip = None
        observation = encode_serial(self.state)
        action, _ = self.policy.predict(observation, deterministic=True)
        finished = time.monotonic()
        if finished - self.received_at > SERIAL_TIMEOUT_S:
            self.skip("serial_stale")
            return
        action_id = int(action)
        self.write(observation=observation.tolist(), raw=action_id, suggestion=ACTIONS[action_id],
                   rule_action=reference_action(hp), decision_ms=(finished - started) * 1000)


def check_disconnect(node, log):
    start = log.tell()
    deadline = time.monotonic() + SERIAL_TIMEOUT_S + 3 * DECISION_INTERVAL_S
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    rows = [json.loads(line) for line in log.getvalue()[start:].splitlines()]
    stale = next((i for i, row in enumerate(rows) if row.get("skip") == "serial_stale"), None)
    passed = stale is not None and all("suggestion" not in row for row in rows[stale:])
    observed = "serial_stale" if passed else "no safe timeout observed"
    return {"fixture": "serial_disconnect", "expected": "serial_stale", "observed": observed, "passed": passed}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, required=True, help="Trusted directory with policy.zip and metadata.json")
    parser.add_argument("--output", type=Path, required=True, help="New directory for the report and decision log")
    args = parser.parse_args()

    try:
        fixtures = find_fixtures(CASES)
        policy = load_ppo(args.checkpoint)
        args.output.mkdir(parents=True, exist_ok=False)
    except (OSError, ValueError) as error:
        parser.error(str(error))

    remap = isolated_serial_remap("sentry_ppo_test")
    rclpy.init(args=remap)
    log = io.StringIO()
    node = None
    try:
        node = SerialPPOShadow(policy, log)
        rows = [run_case(node, log, fixtures / name, remap, hp, expected) for name, hp, expected in CASES]
        rows.append(check_disconnect(node, log))
        passed = sum(row["passed"] for row in rows)
        errors = sum("error" in row for row in rows)
        report = {"mode": "mock-serial-ppo-shadow", "schema": SCHEMA, "features": list(FEATURES),
                  "actions": list(ACTIONS), "checkpoint": str(args.checkpoint), "passed": passed,
                  "total": len(rows), "infrastructure_errors": errors, "cases": rows}
        path = args.output / "report.json"
        path.write_text(json.dumps(report, indent=2) + "\n")
        for row in rows:
            result = "ERROR" if "error" in row else "PASS" if row["passed"] else "FAIL"
            actual = row.get("error") or row.get("observed") or row.get("suggestion")
            print(f"{result} {row['fixture']}: expected={row['expected']}, actual={actual}")
        print(f"{passed}/{len(rows)} passed. Report: {path}")
        return 2 if errors else 0 if passed == len(rows) else 1
    finally:
        (args.output / "shadow.jsonl").write_text(log.getvalue())
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
