# Docker development foundation

Candidate: Isaac ROS release-3.2, Ubuntu 22.04 / ROS 2 Humble. Native aarch64 (Jetson) is the first qualification target; native x86_64 is a secondary, untested target. Do not upgrade JetPack or replace the existing AUBO image to make this build work.

## Host prerequisites

Linux, Git, Git LFS, Python 3 with PyYAML, vcstool, GNU Make, Docker with NVIDIA Container Toolkit/runtime, enough disk space, and access to the upstream registries and apt repositories. Follow [host setup](../docs/HOST_SETUP.md) for Git LFS and the pinned user-local Python environment (vcstool and PyYAML). Verify actual JetPack/L4T compatibility first: [NVIDIA Isaac ROS 3.2 setup](https://nvidia-isaac-ros.github.io/v/release-3.2/getting_started/index.html).

## Build in stages

1. `make host-check`: inspect host; does not install packages or change system settings.
2. `make fetch-isaac`: clone the exact NVIDIA source commit and retrieve LFS files.
3. `make base`: invoke NVIDIA's original build_image_layers.sh with the native platform and ros2_humble keys.
4. `make image`: extend the local base using Dockerfile.lcas. The pinned upstream ROS Dockerfile already includes MoveIt, Servo and Hybrid Planning.
5. `make verify`: start an ephemeral, network-isolated container; check ROS package discovery and CUDA driver initialization. These are smoke checks, not timing or hardware qualification.
6. `make shell`: mount the integration repository, use host UID/GID, and start Bash. The shell has no external network and does not start ROS nodes.

Tags: lcas-isaac-base:3.2-arm64 and lcas-robotics:isaac-3.2-arm64 on Jetson; analogous amd64 tags on x86_64. The original AUBO image is never targeted by these commands.

NVIDIA's builder can read a user-level .isaac_ros_common-config; this backbone refuses to run the base build if such a config exists to avoid unintended overrides. The builder uses host networking for downloading build dependencies. Registry access, package availability, GPU runtime mounts, permissions, and the non-root shell are subject to actual host qualification.

No privileged runtime, host networking, cameras, X11, or robot devices are enabled by the LCAS shell. Later qualification may introduce explicit, narrowly scoped runtime profiles. The upstream NVIDIA run_dev.sh remains available in the pinned checkout as a reference but is not invoked here.

## Reproducibility

Source revisions are pinned. Base-image pulls and apt package versions are not yet digest/version locked; record the resolved base image ID/digests, apt inventory and GPU verification results before declaring a release qualified. No redistribution of vendor binaries is implied.
