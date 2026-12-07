# Recovered M1.6c Servo experiments — historical, not qualified entrypoints

These seven Python files are exact source copies extracted from
`servo-evidence/m1.6c_20261205_031450.tar.gz` (Git blob
`71dfc13839726c13aad67d02e1db4a37b0fe44e8`). The archive, original
configuration, CSVs and logs remain unchanged. Gzip size and CRC were
verified during extraction. Use the archive checksum and compare source
bytes independently before accepting provenance.

| Source | Purpose |
| --- | --- |
| test_joint_jog.py | Initial JointJog functional probe (historical precursor to T010) |
| test_joint_jog_diagnostic.py | JointJog trajectory and feedback traces |
| test_joint_jog_pipeline.py | Controller and collision velocity-scale diagnostics |
| test_servo_frequency.py | Sinusoidal software frequency response (T011 candidate) |
| test_direct_controller.py | Feedback-relative direct controller probe (T012 candidate) |
| test_accumulated_controller.py | Accumulated position-reference probe (T012 candidate) |
| test_controller_horizon.py | 10/20/40 ms horizon sensitivity (T012 candidate) |

## Restrictions and next work

Do not run these scripts directly against a robot or on a host ROS graph.
They are historical research scripts, not supported launch entrypoints.
They need a dedicated isolated mock-only launcher, fresh initial conditions,
command arbitration (especially direct controller probes, with Servo inactive),
bounded timeouts, separate output paths and reviewed acceptance criteria.
Several probes assume near-zero joint positions and use /tmp/lcas-servo;
these assumptions must be reconciled with the current bent-arm mock launch.
The historical PASS markers are not current runtime qualification. Some guards
use Python assertions; never run with optimization enabled.

T001–T010 remain the only default functional suite. T011/T012 are recovered
but not connected; T013 is manual and T014 remains disabled. No physical
actuator dynamics or safety claims follow from these software experiments.
The original Cartesian raw CSV and temporary scripts were not retained and
are not recovered here. See docs/QUALIFICATION_MOVEIT_SERVO.md.
