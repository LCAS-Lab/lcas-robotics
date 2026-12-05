# MoveIt Servo and RViz Qualification

Date: December 4, 2026
Milestone: M1.6 — Intermediate Qualification
Platform: Native AMD64

## 1. Environment

- Ubuntu 22.04 LTS
- AMD Ryzen 9 7900X
- NVIDIA RTX 4060
- NVIDIA driver 610.57.04
- ROS 2 Humble
- Isaac ROS 3.2 integrated Docker environment
- MoveIt Servo 2.5.10
- AUBO i10 mock_components/GenericSystem
- Controller update rate: 200 Hz
- Servo command and publication rate: 50 Hz
- Collision checking enabled
- Isolated Docker network
- ROS_LOCALHOST_ONLY=1
- ROS_DOMAIN_ID=72

No physical robot motion was performed.

## 2. Joint-Space Control

JointJog functional qualification passed.

Software dynamics characterization included:

- Step response identification
- Sinusoidal frequency response from 0.2 to 10 Hz
- Butterworth smoothing coefficient comparison
- Direct joint trajectory controller experiments
- Feedback-relative and accumulated position references
- Trajectory horizon sensitivity

All twelve primary sinusoidal experiments passed.

### Measured Software Velocity Gains

| Configuration | Steady-state gain |
|---|---:|
| Butterworth coefficient 1.5 | 0.362115 |
| Butterworth coefficient 3.0 | 0.284745 |
| Direct feedback-relative reference, 20 ms horizon | 0.497128 |
| Direct accumulated position reference | 1.000151 |

The observed attenuation is attributable to the software
command and controller pipeline under the tested conditions.

The exact interpolation and timing mechanism remains
subject to further investigation.

These measurements do not represent physical actuator dynamics.

## 3. Collision Geometry Investigation

The original allowed collision matrix produced a very small
minimum self-collision clearance of approximately 0.2 mm.

Two additional adjacent-link pairs were investigated:

- base_link / shoulder_Link
- wrist1_Link / wrist2_Link

Pair-isolated angular sweeps found no collisions in the
tested configurations.

The candidate allowed collision matrix preserved the
original collision classification for all 1000 randomized
regression configurations.

The candidate matrix is experimental and mock-specific.
It is not approved for physical hardware operation.

## 4. Cartesian Control

Initial joint configuration:

    [0.0, -0.3, 1.0, 0.2, 1.0, 0.0] rad

Jacobian rank: 6
Jacobian condition number: 9.219975

### Cartesian Velocity Qualification

| Motion | Measured velocity gain | Result |
|---|---:|---|
| Linear X | 0.361496 | PASS |
| Linear Y | 0.361836 | PASS |
| Linear Z | 0.363632 | PASS |
| Angular X | 0.361517 | PASS |
| Angular Y | 0.361928 | PASS |
| Angular Z | 0.362615 | PASS |
| Combined linear X | 0.362145 | PASS |
| Combined angular Z | 0.362162 | PASS |

The mean six-axis velocity gain was approximately 0.3622.

Cross-axis motion was negligible within the tested
local mock configurations.

All Cartesian tests reported normal Servo status,
unit collision velocity scale, and no measured residual
motion after the observation interval.

### Continuous Circular Motion

- Frequency: 0.2 Hz
- Duration: 15 seconds
- Commands: 750
- Ideal radius: 3.978874 mm
- Measured fitted radius: 1.441609 mm
- Circularity ratio: 0.999827
- X velocity gain: 0.362308
- Y velocity gain: 0.362324
- X phase: -4.674744 degrees
- Y phase: -4.665172 degrees
- Sinusoidal fitting RMSE: approximately 20 micrometers
- Final-start distance: 0.160042 mm
- Result: PASS

The circular experiment used open-loop velocity commands,
not closed-loop position trajectory tracking.

Additional Cartesian phase delay remains unexplained.

## 5. RViz Integration

A separate GUI-enabled Docker launcher was implemented:

    make integrated-shell-gui

The existing headless launcher remains available:

    make integrated-shell

GUI support uses X11 socket forwarding and temporary
Xauthority credentials.

Network isolation is retained.

### Visualization Results

- RViz GUI initialization: PASS
- OpenGL 4.6 initialization: PASS
- AUBO i10 URDF parsing: PASS
- RobotModel and TF visualization: PASS
- Live JointJog visualization: PASS
- Human visual observation: PASS
- RViz configuration saved: PASS

NVIDIA hardware rendering acceleration was not
independently confirmed.

### Live Joint Motion

- Joint: shoulder_joint (J1)
- Command velocity: 0.15 rad/s
- Command duration: 3 seconds
- Measured displacement: 9.552090 degrees
- Other joint displacement: negligible
- Residual motion: 0 rad
- Servo status: normal
- Stop service: successful

## 6. Evidence and Reproducibility

The joint-space dynamics archive contains experimental
scripts, configurations, logs, and raw measurements.

The RViz demonstration directory contains the saved
configuration, mock robot description, Servo parameters,
demonstration script, and execution logs.

Cartesian numerical results were recorded from successful
terminal execution. The original Cartesian raw CSV files
and temporary scripts were not preserved before the
headless container was removed.

Cartesian experiments must be repeated to establish
a complete independently reproducible evidence package.

## 7. Remaining Qualification

- Reusable Servo launch system
- Interactive Cartesian teleoperation
- End-effector trajectory visualization
- Dedicated timeout and stopping regression
- Collision and singularity response regression
- Multi-rate performance characterization
- ARM64 / Jetson AGX Orin regression
- Physical AUBO i10 hardware qualification

## 8. Conclusion

The native AMD64 integrated environment successfully
demonstrated joint-space velocity control, six-axis
Cartesian velocity control, combined Cartesian motion,
continuous circular motion, and live RViz visualization
using isolated mock hardware.

This milestone establishes an intermediate research
software baseline, not a physical robot safety certification.

## 9. M1.7a/M1.7b — Unified Launch and Keyboard Control

Date: December 4, 2026
Platform: Native AMD64

Integrated image:
sha256:1736f88a18dc8f0b5a9b64091e6178299a0b30686585669880837bf6f4e90254

### Unified Launch

- Static URDF equivalence: PASS
- SRDF equivalence: PASS
- Servo parameter equivalence: PASS
- Kinematics parameter equivalence: PASS
- RViz configuration equivalence: PASS
- Mock readiness negative test: PASS
- Mock readiness positive test: PASS
- Automatic controller activation: PASS
- Headless launch: PASS
- Headless graceful shutdown: PASS
- Automatic RViz launch: PASS
- GUI motion observation: PASS
- GUI shutdown process cleanup: PASS

### JointJog Numerical Regression

| Environment | J1 displacement [deg] |
|---|---:|
| M1.6 manual startup | 9.552090 |
| M1.7a headless | 9.551674 |
| M1.7a GUI | 9.552978 |

All three runs reported:

- Negligible displacement of other joints
- Zero measured residual motion
- Normal Servo status
- Successful Servo stop service

Maximum displacement spread: 0.001304 degrees.

### Keyboard Control

- Interactive Cartesian commands: operator-confirmed PASS
- Repeated keyboard input: PASS
- Session displacement guard: PASS
- Exception-triggered Servo stop: PASS
- Installed ROS executable: operator-confirmed PASS
- Normal interactive operation: operator-confirmed PASS

### Remaining Qualification

- Launch failure exit-code propagation
- GUI launch shutdown exit-code verification
- Quantitative keyboard stopping response
- Dedicated command timeout regression
- Complete command arbitration
- Collision and singularity response regression
- Reproduction of Cartesian raw experimental data
- ARM64 regression
- Physical robot qualification

No physical robot motion was performed.
