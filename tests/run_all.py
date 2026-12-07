#!/usr/bin/env python3
"""LCAS Robotics unified regression runner."""

import argparse
import json
import platform
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "tests/manifest.json"

ARCHITECTURES = {
    "aarch64": "arm64",
    "x86_64": "amd64",
}

# Explicit allowlist of implemented regression commands.
COMMANDS = {
    "T001": ["make", "check"],
    "T002": ["make", "integrated-verify"],
    "T003": ["make", "integrated-test-mock"],
}


MOVEIT_IDS = {"T004", "T005", "T006", "T007", "T008"}


def load_manifest():
    data = json.loads(MANIFEST.read_text())

    if data["schema_version"] != 1:
        raise RuntimeError("Unsupported manifest version")

    ids = [test["id"] for test in data["tests"]]

    if len(ids) != len(set(ids)):
        raise RuntimeError("Duplicate test IDs")

    if data["safety"]["physical_hardware_allowed"]:
        raise RuntimeError("Physical hardware forbidden")

    return data


def main():
    parser = argparse.ArgumentParser(
        description="LCAS Robotics regression runner"
    )

    selection = parser.add_mutually_exclusive_group(
        required=True
    )

    selection.add_argument("--list", action="store_true")
    selection.add_argument(
        "--group", choices=["smoke", "mock", "moveit", "kinematics", "collision", "planning", "totg"]
    )

    args = parser.parse_args()
    manifest = load_manifest()
    tests = manifest["tests"]

    if args.list:
        print(f"{'ID':6} {'Group':14} {'Profile':12} {'Implementation':16} Test")

        for test in tests:
            status = (
                "READY"
                if test["id"] in COMMANDS or test["id"] in MOVEIT_IDS
                else "NOT CONNECTED"
            )

            print(
                f"{test['id']:6} "
                f"{test['group']:14} "
                f"{test['profile']:12} "
                f"{status:16} "
                f"{test['name']}"
            )

        return 0

    arch = ARCHITECTURES.get(platform.machine())

    if arch not in manifest["architectures"]:
        raise RuntimeError("Unsupported architecture")

    selected = [
        test for test in tests
        if (test["group"] == args.group or
            (args.group == "moveit" and test["id"] in MOVEIT_IDS))
        and test["profile"] == "functional"
    ]

    if not selected:
        raise RuntimeError("No functional tests selected")

    if all(test["id"] in MOVEIT_IDS for test in selected):
        return subprocess.run(
            ["bash", "tests/moveit/run.sh"]
            + [test["id"] for test in selected],
            cwd=ROOT,
            check=False,
        ).returncode

    # Fail closed before executing an incomplete group.
    for test in selected:
        if test["id"] not in COMMANDS:
            raise RuntimeError(
                f"Unimplemented test: {test['id']}"
            )

    print(f"\nArchitecture: {arch}", flush=True)
    print("Profile: functional / mock only", flush=True)

    results = []

    for test in selected:
        test_id = test["id"]

        print(
            f"\n=== {test_id}: {test['name']} ===",
            flush=True
        )

        start = time.monotonic()

        result = subprocess.run(
            COMMANDS[test_id],
            cwd=ROOT,
            check=False,
        )

        elapsed = time.monotonic() - start
        status = "PASS" if result.returncode == 0 else "FAIL"

        results.append((test_id, status, elapsed))

    print("\n=== Regression Summary ===")

    for test_id, status, elapsed in results:
        print(f"{test_id}: {status:4} ({elapsed:.3f} s)")

    passed = sum(
        status == "PASS"
        for _, status, _ in results
    )

    print(f"\nPassed: {passed}/{len(results)}")

    return 0 if passed == len(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
