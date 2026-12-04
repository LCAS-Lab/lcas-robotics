# LCAS AUBO i10 MoveIt 2 Examples

Verified on Jetson AGX Orin 64 GB, December 4, 2026.

## Purpose

Reusable examples and numerical regression tests for
robotics research and education using MoveIt 2 C++ APIs.

## Examples

| Source | Function | Status |
|---|---|---|
| inspect_model.cpp | URDF/SRDF loading | PASS |
| inspect_model.cpp | Forward kinematics | PASS |
| inspect_model.cpp | Self-collision checking | PASS |
| inspect_model.cpp | Randomized ACM regression | PASS |
| test_ik.cpp | KDL inverse kinematics | PASS |
| test_planning.cpp | OMPL RRT-Connect | Pending qualification |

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

1. OMPL geometric path planning.
2. Trajectory time parameterization.
3. Mock trajectory execution.
4. RViz visualization.
5. MoveIt Servo and online control.
