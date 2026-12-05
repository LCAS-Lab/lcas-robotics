# M1.1c — AMD64 Desktop Qualification

Date: December 4, 2026
Status: PASS — AMD64 functional qualification

## Host Environment

- Ubuntu 22.04.5 LTS
- Kernel: 6.8.0-138-generic
- Architecture: x86_64
- CPU: AMD Ryzen 9 7900X, 12 cores / 24 threads
- RAM: 64 GB
- GPU: NVIDIA GeForce RTX 4060, 8 GB
- NVIDIA driver: 610.57.04
- Docker: 29.8.1
- NVIDIA Container Toolkit: 1.20.0-1

## Software Configuration

- ROS 2 Humble
- Isaac ROS 3.2
- MoveIt 2
- AUBO driver: cc6158d
- AUBO description: e094857
- AUBO SDK: 0.24.1-rc.3, build 318754d

AMD64 SDK SHA-256:

    b76fc5024c4e2a91a6b55e4217ce326a3c263ae53091526eedce3eab46609e80

## Docker Image IDs

Isaac ROS foundation:

    sha256:22826e8a83406afdbbc7ce5e7923b9eff048a78aa5815bb274e00d3133025c6e

LCAS foundation:

    sha256:6c406476ce7f0a4772ae0755d271481ffbf1bcc8d1e557447d6107ac5d9e15b6

Integrated AMD64 candidate:

    sha256:1736f88a18dc8f0b5a9b64091e6178299a0b30686585669880837bf6f4e90254

## Qualification Results

| Test | Result |
|---|---|
| Native AMD64 foundation build | PASS |
| ROS 2 package discovery | PASS |
| CUDA initialization | PASS |
| Integrated AUBO build | PASS |
| SDK shared library linkage | PASS |
| Mock hardware interfaces | 12 command + 12 state |
| Mock trajectory action | SUCCEEDED |
| Final joint feedback | PASS |
| Collision geometry loading | 8/8 |
| Forward kinematics | 3/3 PASS |
| Randomized collision regression | 1000/1000 PASS |
| Filtered collision states | 140 |
| Filtered collision-free states | 860 |
| Local IK regression | 50/50 PASS |
| Maximum IK position error | 9.735 um |
| Maximum IK orientation error | 7.114 urad |
| Mean IK computation time | 30.52028 us |
| Maximum IK computation time | 78.459 us |
| OMPL geometric planning | 2/2 PASS |
| OMPL planning time | 1280.30–1303.19 ms |
| Validated states | 103 per run |
| Geometric waypoints | 35 per run |

## Architecture

The integrated build system supports native ARM64 and AMD64
using architecture-specific base images, SDK archives,
checksums, and candidate image tags.

The standalone ARM64 baseline remains unchanged.
No vendor source modifications were made.

## Reproduction

    make setup-host
    source ~/.venvs/lcas-tools/bin/activate
    make fetch-isaac
    make fetch-vendor
    make base
    make image
    make verify

Set AUBO_SDK_ARCHIVE to the checksum-pinned native SDK ZIP.

    make integrated-image
    make integrated-verify
    make integrated-test-mock
    make integrated-shell

See the MoveIt example README for model, IK, collision,
and OMPL regression commands.

## Limitations

- No physical robot commands were issued.
- The collision exclusion matrix remains provisional.
- IK timing is not a worst-case latency measurement.
- OMPL timing is based on two stochastic planner runs.
- Hard real-time performance is not qualified.
- FIFO real-time scheduling was unavailable.
- Existing ROS controller deprecation warnings remain.
- SDK checksum pins the downloaded archive; independent
  vendor authenticity verification remains unavailable.
- ARM64 regression after the cross-platform refactoring
  remains pending.
- TOTG and full trajectory execution are separate milestones.
