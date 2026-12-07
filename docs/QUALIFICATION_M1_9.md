# M1.9 — Unified regression qualification

Date: 2026-12-07. Scope: native ARM64 and AMD64 isolated mock functional regression only.

## Recorded qualification

| Platform | Tested commit | Tests | Sum of batch durations | Evidence |
| --- | --- | --- | ---: | --- |
| Jetson AGX Orin (ARM64) | d118c8e | 10/10 PASS | 102.277 s | [Report](../qualification/arm64/m1.9-post-refactoring_20261207/suite.1n7t5meg/report.json) |
| Desktop RTX 4060 (AMD64) | 30c866a | 10/10 PASS | 54.799 s | [Report](../qualification/amd64/m1.9-post-refactoring_20261207/suite.r54x9enk/report.json) |
| Desktop RTX 4060 (AMD64), after historical recovery | 1e97f6e | 10/10 PASS | 54.306 s | [Report](../qualification/amd64/m1.9-final_20261207/suite.icixlopt/report.json) |

All three reports record clean working trees and zero exit codes for all five batches.
The difference from d118c8e to 30c866a is evidence only. The later 1e97f6e
adds historical experiment source, documentation and non-functional manifest
entries; it does not change the functional backends or acceptance criteria.
ARM64 has not rerun that later exact commit. Batch times include setup,
builds, startup and shutdown and are not algorithm-only benchmarks.

Native integrated image IDs:

- ARM64: sha256:d8b9d79dd035937e5603426c94ad966d822ab7633e7ee3434aa8d19a68062bd1
- AMD64: sha256:1736f88a18dc8f0b5a9b64091e6178299a0b30686585669880837bf6f4e90254

## Reproduction and source ownership

Run `make test-list` and `make test-all` from main with the native candidate
image installed. See [tests](../tests/README.md). T001–T010 are the only default
functional tests. ROS C++ regression code lives in its package's test/
directory; orchestration is under tests/. Historical Servo research probes
are under experiments/servo/historical_m1.6c. All seven restored Python files
were compared byte-for-byte against the original archive on AMD64 by the
operator (7/7 PASS).

Preserved evidence includes suite, MoveIt and Servo directories. Run
`sha256sum -c SHA256SUMS` within each preserved run directory. Report JSON
retains original absolute backend evidence paths; use the sibling directory
with the same basename in the preserved bundle when inspecting on another host.

## Git integration

Main was fast-forwarded to 1e97f6e, with no force push. Final AMD64 evidence
was committed at 12c7571. Both obsolete remote branches were deleted after
checking ancestry. Desktop local branches were consolidated to main; the
Jetson local checkout and historical stashes are retained pending operator
review. No Docker images or historical evidence were deleted.

## Remaining work and limitations

- Extended T011/T012 sources recovered, not connected or requalified.
- T013 is manual; T014 physical integration remains disabled.
- Launch failure/exit-code propagation, complete timeout management and
  independent failure-path tests remain open.
- Collision and IK tests are bounded numerical regressions, not physical
  safety certification. IK collision results are reported but not enforced.
- No physical motion qualification, actuator dynamics, full command
  arbitration or hard real-time guarantees are established by M1.9.
- Requalify rebuilt images, new hosts and future implementation changes.
