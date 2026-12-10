"""Compare model suggestions to expected actions using the existing ROS fixtures."""

import argparse
import io
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_prefix
import rclpy

# Expected answers use a full HP of 400 and a stationary robot without a goal.
CASES = (
    ("test_1", 400, "go_central"),
    ("test_3", 40, "go_supply"),
    ("test_4", 200, "hold_position"),
)


def find_fixtures(cases):
    fixtures = Path(get_package_prefix("cod_behavior")) / "lib" / "cod_behavior"
    for name, _, _ in cases:
        if not os.access(fixtures / name, os.X_OK):
            raise FileNotFoundError(f"Missing compiled fixture: {fixtures / name}")
    return fixtures


def isolated_serial_remap(prefix):
    os.environ["ROS_DOMAIN_ID"] = "88"
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    os.environ.pop("ROS_STATIC_PEERS", None)
    return ["--ros-args", "--remap", f"/SerialReceiveData:=/{prefix}_{os.getpid()}/SerialReceiveData"]


def run_case(node, log, binary, remap, hp, expected):
    start = log.tell()
    argv = [str(binary), *remap, "--log-level", "warn"]
    process = subprocess.Popen(argv, stdout=subprocess.DEVNULL)
    try:
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline and process.poll() is None:
            rclpy.spin_once(node, timeout_sec=.1)
            for line in log.getvalue()[start:].splitlines():
                reply = json.loads(line)
                if reply["state"]["hp"] == hp and "decision_ms" in reply:
                    return {
                        "fixture": binary.name, "hp": hp, "expected": expected,
                        "suggestion": reply["suggestion"], "raw": reply["raw"],
                        "rule_action": reply["rule_action"], "decision_ms": reply["decision_ms"],
                        "passed": reply["suggestion"] == expected and reply["rule_action"] == expected,
                    }
        code = process.poll()
        return {
            "fixture": binary.name, "hp": hp, "expected": expected, "passed": False,
            "error": f"fixture exited with status {code}" if code is not None else "no model reply before timeout",
        }
    finally:
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=2)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("base", "adapter", "output"):
        parser.add_argument(f"--{name}", type=Path, required=True)
    args = parser.parse_args()
    from evaluate_sentry_llm_nav import load_decider
    from sentry_llm_shadow import SentryShadow
    from train_sentry_llm import ACTIONS, label

    try:
        fixtures = find_fixtures(CASES)
    except FileNotFoundError as error:
        parser.error(str(error))

    infer = load_decider(args.base, args.adapter)
    args.output.mkdir(parents=True, exist_ok=False)
    remap = isolated_serial_remap("sentry_llm_test")
    rclpy.init(args=remap)
    node = None
    log = io.StringIO()
    try:
        node = SentryShadow(max_hp=400, poses={}, infer=infer, actions=ACTIONS,
                            rule=label, log=log, serial_test=True)
        rows = []
        for name, hp, expected in CASES:
            row = run_case(node, log, fixtures / name, remap, hp, expected)
            rows.append(row)
            result = "ERROR" if "error" in row else "PASS" if row["passed"] else "FAIL"
            print(f"{result} {name}: expected={expected} actual={row.get('suggestion') or row.get('error')}", flush=True)
        infrastructure_errors = sum("error" in row for row in rows)
        passed = sum(row["passed"] for row in rows)
        report = {"mode": "mock-serial-shadow", "max_hp": 400,
                  "passed": passed, "total": len(rows), "infrastructure_errors": infrastructure_errors,
                  "cases": rows}
        path = args.output / "report.json"
        path.write_text(json.dumps(report, indent=2) + "\n")
        print(f"{passed}/{len(rows)} passed. Report: {path}", flush=True)
        return 2 if infrastructure_errors else 0 if passed == len(rows) else 1
    finally:
        (args.output / "shadow.jsonl").write_text(log.getvalue())
        if node is not None:
            node.worker.shutdown(cancel_futures=True)
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
