# Qualification roadmap

## M0 — Independent reference environments

- Repository and Docker backbone.
- Standalone AUBO environment.
- Isaac ROS foundation.
- Host and GPU configuration.

## M1 — AUBO and MoveIt 2 integration

- M1.0: Baseline inventory and documentation — PASS.
- M1.1: Integrated Docker image — PASS.
- M1.2: Integrated functional regression — PASS.
- M1.3: FK, IK and collision regression — PASS.
- M1.4a: OMPL geometric planning — PASS.
- M1.4b: Standalone TOTG and CSV export — PASS.
- M1.5: Mock trajectory execution and RViz.
- M1.6: Mock MoveIt Servo — PASS.
- M1.7: Reusable isolated mock Servo launch and keyboard control — initial AMD64 qualification passed.
- M1.9: Unified functional regression, source separation, historical source recovery and common main — PASS for mock functional scope on ARM64 and AMD64. See [qualification](QUALIFICATION_M1_9.md).
- Physical integration remains a separate, unqualified lane.

## Future research milestones

- Physics simulation and hardware regression.
- GPU-accelerated motion planning and cuMotion.
- Online trajectory generation and command arbitration.
- Real-time performance qualification.
- MPC and MPPI.
- Perception-driven manipulation and visual servoing.

## Validation policy

Mock hardware, physics simulation, then physical hardware.
Physical motion requires separate operator approval.
Each milestone records its configuration, evidence,
test results and unresolved limitations.
