# M1 — AUBO and Isaac ROS Integration

Date: December 4, 2026

Status: M1.2 functional qualification passed.

## Environment

- Jetson AGX Orin 64 GB, ARM64
- Ubuntu 22.04.5 LTS
- ROS 2 Humble
- Isaac ROS 3.2
- MoveIt 2 and MoveIt Servo 2.5.9
- Controller Manager 2.52.0
- Joint Trajectory Controller 2.50.1
- CUDA 12.6

## Image identity

Parent:
lcas-robotics:isaac-3.2-arm64

sha256:801fe35ffd696f365e389296b16525658eaf68605e38b100c672f1139fdf3cf3

Integrated candidate:
lcas-robotics:aubo-isaac-3.2-arm64-candidate

sha256:d8b9d79dd035937e5603426c94ad966d822ab7633e7ee3434aa8d19a68062bd1

## Vendor dependencies

- Driver: cc6158da0cd224f5bf6a5b96f0e9012e8d6ff371
- Description: e094857c2918d9d6f5c4341dcb8f63e8f30d5215
- SDK: 0.24.1-rc.3-Linux_aarch64+318754d
- No vendor source modifications.

## Build results

- Total build time: 121.25 seconds.
- Colcon build time: 36.6 seconds.
- Four AUBO packages successfully compiled.
- Original reference images preserved.

## Build troubleshooting

The inherited Yarn APT repository caused apt-get update
to fail with NO_PUBKEY 62D54FD4003F6525.

Dockerfile.integrated disables the Yarn repository only
in the integrated image. APT signature verification
remains enabled. No host or parent image changes were needed.

## Package compatibility

- Parent packages: 2225
- Integrated packages: 2226
- Added: 1 (python3-graphviz)
- Removed: 0
- Version changes: 9

Updated packages:
curl, git, libcap2-bin, libcurl4-openssl-dev,
libcurl4, python3-rosdep, python3-rosdep-modules,
python3-rospkg-modules, ros-humble-ros2controlcli.

Core MoveIt, ros2_control and CUDA package versions
were unchanged.

ros2controlcli changed from 2.52.0 to 2.54.4.
Its service-level compatibility remains to be verified.

## Functional qualification

| Test | Result |
|---|---|
| Integrated ROS package discovery | PASS |
| AUBO SDK shared library linkage | PASS |
| CUDA initialization | PASS |
| Integrated manual mock regression | PASS |
| Integrated automated mock regression | PASS |
| Standalone automated mock regression | PASS |
| Original Isaac ROS smoke test | PASS |
| Integrated development shell | PASS |

Both mock environments verified:
- Active GenericSystem hardware.
- 12 command and 12 state interfaces.
- Two active controllers.
- Successful FollowJointTrajectory action.
- J1 endpoint of 0.1 rad.
- Remaining joints at zero.
- Graceful shutdown.

## Reproduction

    make integrated-image
    make integrated-verify
    make integrated-test-mock
    make integrated-shell

Independent reference checks:

    make aubo-test-mock
    make verify

## Limitations

- APT dependency versions are not fully locked.
- CUDA kernel computation has not been tested.
- MoveIt motion planning has not been tested.
- Physical hardware regression remains pending.
- Hard real-time performance is not established.
- FIFO real-time scheduling was unavailable.
- Legacy SDK and ROS deprecation warnings remain.

## Evidence

Operator-provided terminal results, December 4, 2026.

Host evidence:
- m1_integrated_build_20261204_161912.log
- m1_integration_verification/base-packages.tsv
- m1_integration_verification/integrated-packages.tsv
- m1_integration_verification/integrated-mock.log

## Next step

M1.3 — AUBO i10 MoveIt configuration and model validation.
