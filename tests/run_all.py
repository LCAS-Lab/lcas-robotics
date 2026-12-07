#!/usr/bin/env python3
"""LCAS Robotics functional regression orchestrator (mock only)."""

import argparse
import hashlib
import json
import platform
import re
import subprocess
import tempfile
import time
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
MANIFEST = ROOT / "tests/manifest.json"
ARCHITECTURES = {"aarch64": "arm64", "x86_64": "amd64"}
COMMANDS = {
    "T001": ["make", "check"],
    "T002": ["make", "integrated-verify"],
    "T003": ["make", "integrated-test-mock"],
}
MOVEIT_IDS = {"T004", "T005", "T006", "T007", "T008"}
SERVO_IDS = {"T009", "T010"}
IMPLEMENTED = set(COMMANDS) | MOVEIT_IDS | SERVO_IDS
GROUPS = ["smoke", "mock", "moveit", "kinematics", "collision",
          "planning", "totg", "servo"]


def load_manifest():
    data = json.loads(MANIFEST.read_text())
    if data["schema_version"] != 1:
        raise RuntimeError("Unsupported manifest version")
    ids = [test["id"] for test in data["tests"]]
    if len(ids) != len(set(ids)):
        raise RuntimeError("Duplicate test IDs")
    if data["safety"] != {
        "network": "none", "ros_localhost_only": True,
        "ros_domain_id": 72, "physical_hardware_allowed": False,
    }:
        raise RuntimeError("Unexpected safety policy")
    functional = {t["id"] for t in data["tests"]
                  if t["profile"] == "functional"}
    if functional != IMPLEMENTED:
        raise RuntimeError("Functional registry differs from implemented tests")
    return data


def capture(command):
    return subprocess.check_output(command, cwd=ROOT, text=True).strip()


def run_batch(ids, command, out, backend=False):
    label = "-".join(ids)
    log = out / (label + ".log")
    start = time.monotonic()
    statuses = {}
    evidence = None
    rc = 1
    print("\n=== {} ===".format(label), flush=True)
    with log.open("w", encoding="utf-8") as handle:
        try:
            with subprocess.Popen(
                command, cwd=ROOT, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, text=True,
                encoding="utf-8", errors="replace"
            ) as proc:
                for line in proc.stdout:
                    print(line, end="", flush=True)
                    handle.write(line)
                    if backend:
                        match = re.fullmatch(
                            r"LCAS_RESULT (T\d{3}) (PASS|FAIL)", line.strip())
                        if match and match[1] in ids:
                            statuses[match[1]] = match[2]
                        if line.startswith("Evidence: "):
                            evidence = line.strip().split(": ", 1)[1]
                rc = proc.wait()
        except OSError as exc:
            print(str(exc), flush=True)
            handle.write(str(exc) + "\n")
    elapsed = time.monotonic() - start
    if not backend:
        statuses = {ids[0]: "PASS" if rc == 0 else "FAIL"}
    else:
        statuses = {i: statuses.get(i, "FAIL") for i in ids}
        if rc and all(s == "PASS" for s in statuses.values()):
            statuses = dict.fromkeys(ids, "FAIL")
        if not evidence:
            statuses = dict.fromkeys(ids, "FAIL")
    return {
        "ids": ids, "statuses": statuses, "exit_code": rc,
        "elapsed_seconds": round(elapsed, 3), "log": log.name,
        "backend_evidence": evidence,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    selection = parser.add_mutually_exclusive_group(required=True)
    selection.add_argument("--list", action="store_true")
    selection.add_argument("--all", action="store_true")
    selection.add_argument("--group", choices=GROUPS)
    args = parser.parse_args()
    manifest = load_manifest()
    tests = manifest["tests"]

    if args.list:
        print(f"{'ID':6} {'Group':14} {'Profile':12} {'Implementation':16} Test")
        for test in tests:
            status = "READY" if test["id"] in IMPLEMENTED else "NOT CONNECTED"
            print(f"{test['id']:6} {test['group']:14} {test['profile']:12} "
                  f"{status:16} {test['name']}")
        return 0

    arch = ARCHITECTURES.get(platform.machine())
    if arch not in manifest["architectures"]:
        raise RuntimeError("Unsupported architecture")
    ids = [t["id"] for t in tests
           if t["profile"] == "functional" and
           (args.all or t["group"] == args.group or
            (args.group == "moveit" and t["id"] in MOVEIT_IDS))]
    if not ids or not set(ids) <= IMPLEMENTED:
        raise RuntimeError("No valid functional tests selected")
    if set(ids) & SERVO_IDS and not SERVO_IDS <= set(ids):
        raise RuntimeError("Servo readiness and JointJog must run together")

    root = ROOT / "outputs/regression" / arch
    root.mkdir(parents=True, exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix="suite.", dir=root))
    metadata = {
        "utc": datetime.now(timezone.utc).isoformat(),
        "git_commit": capture(["git", "rev-parse", "HEAD"]),
        "git_status": capture(["git", "status", "--porcelain"]),
        "architecture": arch, "host": platform.platform(),
        "selected": ids, "profile": "functional",
    }
    (out / "environment.json").write_text(json.dumps(metadata, indent=2) + "\n")
    print(f"Architecture: {arch}; functional / mock only", flush=True)
    batches = []
    for test_id, command in COMMANDS.items():
        if test_id in ids:
            batches.append(run_batch([test_id], command, out))
    for backend, supported in (("moveit", MOVEIT_IDS), ("servo", SERVO_IDS)):
        selected = sorted(set(ids) & supported)
        if selected:
            batches.append(run_batch(selected, ["bash", f"tests/{backend}/run.sh"]
                                     + selected, out, backend=True))
    statuses = {i: s for batch in batches for i, s in batch["statuses"].items()}
    passed = sum(statuses.get(i) == "PASS" for i in ids)
    ok = passed == len(ids) and all(b["exit_code"] == 0 for b in batches)
    results = {i: statuses.get(i, "FAIL") for i in ids}
    report = dict(metadata, batches=batches, results=results,
                  passed=passed, total=len(ids), status="PASS" if ok else "FAIL")
    (out / "report.json").write_text(json.dumps(report, indent=2) + "\n")
    lines = ["# LCAS Robotics regression", "", f"Commit: {metadata['git_commit']}",
             f"Architecture: {arch}", "", "| Test | Result |", "| --- | --- |"]
    lines += [f"| {i} | {results[i]} |" for i in ids]
    lines += ["", f"Passed: {passed}/{len(ids)}", f"Overall: {report['status']}",
              "", "Backend evidence and batch timings are in report.json."]
    (out / "report.md").write_text("\n".join(lines) + "\n")
    checksums = []
    for path in sorted(out.iterdir()):
        if path.is_file() and path.name != "SHA256SUMS":
            checksums.append(f"{hashlib.sha256(path.read_bytes()).hexdigest()}  {path.name}")
    (out / "SHA256SUMS").write_text("\n".join(checksums) + "\n")

    print("\n=== Regression Summary ===")
    for i in ids:
        print(f"{i}: {results[i]}")
    for batch in batches:
        print(f"{','.join(batch['ids'])}: {batch['elapsed_seconds']:.3f} s (batch)")
    print(f"Passed: {passed}/{len(ids)}")
    print(f"Overall: {report['status']}")
    print(f"Suite evidence: {out}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
