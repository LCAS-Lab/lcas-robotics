# LCAS AUBO i10 MoveIt 2 Examples

Verified on Jetson AGX Orin 64 GB, December 4, 2026.

## Purpose

Reusable examples and numerical regression tests for
robotics research and education using MoveIt 2 C++ APIs.

## Examples

The C++ regression sources are in this package's `test/` directory.
Executable names and build/install behavior are unchanged. Run the automated
suite from the repository root with `make test-moveit`.

| Source | Function | Status |
|---|---|---|
| inspect_model.cpp | URDF/SRDF loading | PASS |
| inspect_model.cpp | Forward kinematics | PASS |
| inspect_model.cpp | Self-collision checking | PASS |
| inspect_model.cpp | Randomized ACM regression | PASS |
| test_ik.cpp | KDL inverse kinematics | PASS |
| test_planning.cpp | OMPL RRT-Connect | PASS |

## Verified results

- Six-DOF planning group.
- Eight collision geometries loaded.
- Three initial FK configurations evaluated.
- Five provisional adjacent-link collision exclusions.
- Randomized collision regression: 1000/1000 PASS.
- Colliding configurations: 140/1000.
- Collision-free configurations: 860/1000.
- Eight retained non-adjacent collision pairs.
- FK-IK consistency: 50/50 PASS.
- Colliding IK solutions: 0/50.
- Maximum position error: 9.735 micrometers.
- Maximum orientation error: 7.114 microradians.
- Mean IK computation time: 0.078748520 ms.
- Maximum IK computation time: 0.273851000 ms.

## Build

From the repository root on the host:

    make integrated-shell

Inside the container:

    cd /workspaces/lcas/lcas_ws
    colcon build --packages-select lcas_aubo_i10_moveit_config --symlink-install
    source install/local_setup.bash

## Generate the robot description

    DESC="$(ros2 pkg prefix aubo_description)/share/aubo_description"

    xacro "$DESC/urdf/xacro/inc/aubo_ros2.xacro" \
        aubo_type:=aubo_i10 \
        use_fake_hardware:=true \
        fake_sensor_commands:=false \
        robot_ip:=127.0.0.1 \
        prefix:= > /tmp/aubo_i10_inspect.urdf

The legacy Xacro retains the physical hardware plugin.
This URDF is for model inspection only, not hardware bring-up.

## Run model and collision regression

    ros2 run lcas_aubo_i10_moveit_config inspect_model \
        /tmp/aubo_i10_inspect.urdf \
        src/lcas_aubo_i10_moveit_config/config/aubo_i10.srdf

## Run inverse kinematics regression

Use the kinematics configuration under config/kinematics.yaml,
wrapped in ROS parameters under lcas_ik_test/ros__parameters/
robot_description_kinematics.

The test executable accepts the URDF and SRDF file paths,
followed by --ros-args --params-file <parameter-file>.

## Limitations

- Collision exclusions are provisional.
- IK results describe local convergence near the seed.
- Physical robot accuracy has not been established.
- Actual gripper and payload geometry are not included.
- No physical robot commands were issued.
- Hard real-time performance has not been established.
- Package licensing and full tutorial documentation remain pending.

## Next steps

1. OMPL geometric path planning — PASS (initial case).
2. Trajectory time parameterization — PASS (initial case).
3. Mock trajectory execution.
4. RViz visualization.
5. MoveIt Servo and online control.


## M1.4 — OMPL geometric planning qualification

Verified on Jetson AGX Orin, December 4, 2026.

- Planner: geometric::RRTConnect.
- Start: [0, 0, 0, 0, 0, 0] rad.
- Goal: [0, -0.3, 1.0, 0.2, 1.0, 0] rad.
- Planning budget: 5 seconds.
- Measured planning time: 2123.89 ms.
- Waypoints: 35.
- Independently validated path states: 103/103.
- Maximum interpolation increment per joint: 0.01 rad.
- Joint-space path length: 1.45936 rad.
- Start error: 0 rad.
- Maximum goal error: 8.51412e-05 rad.
- Sampled collisions: 0.
- Joint bounds violations: 0.
- Result: PASS.

### Reproduce

After generating the URDF and building the overlay
as described above:

    PKG=src/lcas_aubo_i10_moveit_config

Generate the ROS parameter file:

    python3 -c 'import yaml; from pathlib import Path; p=Path("src/lcas_aubo_i10_moveit_config/config/ompl_planning.yaml"); Path("/tmp/lcas_planning_params.yaml").write_text(yaml.safe_dump({"lcas_planning_test":{"ros__parameters":{"ompl":yaml.safe_load(p.read_text())}}}))'

Run:

    ros2 run lcas_aubo_i10_moveit_config test_planning \
        /tmp/aubo_i10_inspect.urdf \
        "$PKG/config/aubo_i10.srdf" \
        --ros-args --params-file /tmp/lcas_planning_params.yaml

### Limitations

- Single planning problem and stochastic planner run.
- Provisional self-collision matrix.
- No external obstacles or payload geometry.
- Discrete collision validation, not continuous certification.
- Planning volume warning observed.
- Standalone TOTG regression passed under M1.4b; MoveGroup pipeline integration remains pending.
- No physical robot commands issued.

## M1.4b — Trajectory time parameterization

Verified on Jetson AGX Orin, December 4, 2026.

### Configuration

- Algorithm: TimeOptimalTrajectoryGeneration (TOTG).
- Joint velocity limit: 0.5 rad/s.
- Joint acceleration limit: 1.0 rad/s^2.
- Velocity and acceleration scaling: 0.2.
- Effective velocity limit: 0.1 rad/s.
- Effective acceleration limit: 0.2 rad/s^2.
- Path tolerance: 0.001 rad.
- Resampling interval: 0.05 s.
- Minimum angle change: 0.0001 rad.

### Verified results

| Metric | Result |
|---|---:|
| OMPL planning time | 2611.59 ms |
| Geometric waypoints | 35 |
| Validated geometric states | 103 |
| Retiming computation | 18.1228 ms |
| Trajectory duration | 10.5006 s |
| Timed waypoints | 212 |
| Validated retimed states | 212 |
| Peak velocity | 0.1 rad/s |
| Peak acceleration | 0.2 rad/s^2 |

All numerical acceptance criteria passed.

### Reproduce

Use test_planning with the following ROS parameters:

- ompl: configuration from config/ompl_planning.yaml.
- robot_description_planning: config/joint_limits.yaml.
- retime: true.

Setting retime to false preserves the original
geometric planning example.

### Limitations

- Initial mock planning limits, not certified hardware limits.
- Discrete collision and waypoint constraint validation.
- Controller interpolation remains unverified.
- No physical robot commands issued.
- No hard real-time guarantees.

## Unified Mock Servo Environment

### Launch

On the host:

    make integrated-shell-gui

Inside the container:

    cd /workspaces/lcas/lcas_ws
    colcon build --packages-select lcas_aubo_i10_moveit_config --symlink-install
    source install/local_setup.bash
    ros2 launch lcas_aubo_i10_moveit_config servo_demo.launch.py

For headless operation:

    ros2 launch lcas_aubo_i10_moveit_config servo_demo.launch.py rviz:=false

### Cartesian Keyboard Control

Open a second terminal in the same container and source
the ROS, vendor, and LCAS workspace overlays.

    ros2 run lcas_aubo_i10_moveit_config keyboard_servo.py

| Keys | Command |
|---|---|
| W / S | +/- X translation |
| A / D | +/- Y translation |
| R / F | +/- Z translation |
| J / L | +/- Roll |
| I / K | +/- Pitch |
| U / O | +/- Yaw |
| SPACE | Stop jog |
| Q / Ctrl+C | Stop Servo and exit |

Default parameters:

- Linear command: 0.03 m/s
- Angular command: 0.15 rad/s
- Command rate: 50 Hz
- Jog pulse: 250 ms
- Reference frame: base_link
- Session joint displacement threshold: 0.25 rad
- Feedback watchdog: 200 ms

Repeated keyboard input extends the jog duration.

### Restrictions

This environment is qualified for isolated mock hardware only.
Physical robot operation is not authorized.

Keyboard stopping is not an emergency stop mechanism.
Publisher discovery is not comprehensive command arbitration.
