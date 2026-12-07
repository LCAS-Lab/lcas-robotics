# LCAS Robotics regression tests

M1.9 connects the existing tests without changing numerical acceptance criteria.
Use the native integrated image already built for your architecture.

## Source ownership

- `tests/mock/`: standalone/integrated mock trajectory wrapper and Python test.
- `tests/moveit/`: numerical regression orchestration; C++ sources live in
  `lcas_ws/src/lcas_aubo_i10_moveit_config/test/` (built by colcon).
- `tests/servo/`: headless Servo orchestration and JointJog regression.
- `scripts/`: infrastructure, including the compatibility mock entrypoint.
- The ROS package's `scripts/verify_mock.py` is a runtime startup guard,
  not a test-only script; `keyboard_servo.py` is a runtime demo.
- `experiments/servo/`: research analysis (not a default regression).
- `qualification/`: preserved, reviewed evidence; `outputs/`: generated output.

## Commands

| Command | Tests |
| --- | --- |
| `make test-list` | Registry and implementation status |
| `make test-smoke` | T001–T002 |
| `make test-mock` | T003 |
| `make test-moveit` | T004–T008 in one clean build |
| `make test-kinematics` | T004, T006 |
| `make test-collision` | T005 |
| `make test-planning` | T007 |
| `make test-totg` | T008 |
| `make test-servo` | T009–T010 headless mock |
| `make test-all` | T001–T010, sequential |

The MoveIt backend uses a read-only repository mount, an isolated network,
the native image ID and a disposable workspace. It launches no controllers.
T004/T005 share the existing inspect_model executable and its exit status.
Evidence is saved under outputs/regression/<arch>/moveit.* with raw logs,
parameters, trajectory CSV (when selected), result records and SHA-256 checksums.
The runner reports failure for an unsuccessful or incomplete required test.

T011–T014 are not connected and are excluded from the functional suite.
Historical T011/T012 source recovery is documented in
[experiments/servo/historical_m1.6c](../experiments/servo/historical_m1.6c/README.md).
Those probes are not current runnable regression entrypoints.
Servo runs the original JointJog script (copied byte-for-byte from historical
RViz evidence) after the existing mock readiness guard. It requires network
isolation, GenericSystem, normal Servo status, bounded motion and stop service
success. It is headless, not a new RViz GUI qualification.

Every runner invocation creates a suite.* directory under outputs/regression/<arch>
with batch console logs, report.json, report.md and SHA256SUMS. MoveIt and
Servo preserve detailed evidence in separate backend directories referenced
by report.json. Batch timings include setup; shared build times are not
reported as individual test durations. The full suite builds MoveIt and Servo
separately. The existing IK acceptance criteria are
unchanged; collision-free IK solutions are reported but not enforced by that
executable. Functional tests do not establish physical robot safety or
hard real-time performance. ARM64 MoveIt backend passed at e7e30d0 (T004–T008, 15/15 evidence
checksums). The full functional suite passed on ARM64 at 7cb9cd5 (10/10, 101.341 s,
clean working tree), preserved in qualification/arm64/m1.9-unified_20261207.
After source relocation, ARM64 at d118c8e and AMD64 at 30c866a both passed
T001–T010. AMD64 repeated the suite after historical source recovery at
1e97f6e (10/10 PASS). See [M1.9 qualification](../docs/QUALIFICATION_M1_9.md)
for precise commit and evidence references. Launch shutdown exit-code
propagation, complete timeout management and extended experiments remain
follow-up work.
