# LCAS Robotics regression tests

M1.9 connects the existing tests without changing numerical acceptance criteria.
Use the native integrated image already built for your architecture.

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

The MoveIt backend uses a read-only repository mount, an isolated network,
the native image ID and a disposable workspace. It launches no controllers.
T004/T005 share the existing inspect_model executable and its exit status.
Evidence is saved under outputs/regression/<arch>/moveit.* with raw logs,
parameters, trajectory CSV (when selected), result records and SHA-256 checksums.
The runner reports failure for an unsuccessful or incomplete required test.

T009–T014 are not connected yet. No test-all target is provided until all
functional tests are connected. The existing IK acceptance criteria are
unchanged; collision-free IK solutions are reported but not enforced by that
executable. Functional tests do not establish physical robot safety or
hard real-time performance. ARM64 and AMD64 runtime qualification of this
new backend remains pending.
