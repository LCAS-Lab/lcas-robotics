#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
machine="$(uname -m)"
case "$machine" in
  aarch64) arch=arm64 ;;
  x86_64) arch=amd64 ;;
  *) echo "Unsupported native architecture: $machine" >&2; exit 2 ;;
esac
base="lcas-isaac-base:3.2-$arch"
image="lcas-robotics:isaac-3.2-$arch"
integrated=0

case "${1:-}" in
  integrated-verify|integrated-shell|integrated-shell-gui)
    image="lcas-robotics:aubo-isaac-3.2-$arch-candidate"
    integrated=1
    set -- "${1#integrated-}"
    ;;
esac
common="$root/vendor_ws/src/isaac_ros_common"
command -v docker >/dev/null
case "${1:-}" in
  base)
    [[ -f "$common/scripts/build_image_layers.sh" ]] || { echo 'Run make fetch-isaac first.' >&2; exit 1; }
    [[ "$(git -C "$common" rev-parse HEAD)" == fcf4d9e17f8f0a7f47f1d22d6a18421ce3768c01 ]] || { echo 'Unexpected Isaac ROS revision.' >&2; exit 1; }
    [[ -z "$(git -C "$common" status --porcelain)" ]] || { echo 'Isaac ROS checkout is dirty.' >&2; exit 1; }
    [[ ! -e "$HOME/.isaac_ros_common-config" && ! -e "$common/scripts/.isaac_ros_common-config" ]] || { echo 'Review existing Isaac ROS build configuration before proceeding.' >&2; exit 1; }
    bash "$common/scripts/build_image_layers.sh" --image_key "$machine.ros2_humble" --image_name "$base"
    docker image inspect "$base" --format '{{.Id}}'
    ;;
  image)
    docker image inspect "$base" >/dev/null || { echo 'Run make base first.' >&2; exit 1; }
    docker build --pull=false --build-arg "BASE_IMAGE=$base" -f "$root/docker/Dockerfile.lcas" -t "$image" "$root/docker"
    docker image inspect "$image" --format '{{.Id}}'
    ;;
  verify|shell|shell-gui)
    docker image inspect "$image" >/dev/null || { echo 'Run make image first.' >&2; exit 1; }
    args=(--rm --network none --runtime nvidia --user "$(id -u):$(id -g)" -e HOME=/tmp -e ROS_HOME=/tmp/.ros -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=72 -e NVIDIA_DRIVER_CAPABILITIES=all)
    args+=(-e LCAS_INTEGRATED="$integrated")
    if [[ "$arch" == arm64 ]]; then
      args+=(-e NVIDIA_VISIBLE_DEVICES=nvidia.com/gpu=all,nvidia.com/pva=all)
    else
      args+=(-e NVIDIA_VISIBLE_DEVICES=all)
    fi
    if [[ "$1" == shell-gui ]]; then
      [[ -n "${DISPLAY:-}" ]] || {
        echo "DISPLAY is not configured." >&2
        exit 1
      }

      [[ -d /tmp/.X11-unix ]] || {
        echo "X11 socket directory is missing." >&2
        exit 1
      }

      command -v xauth >/dev/null

      host_auth="${XAUTHORITY:-$HOME/.Xauthority}"

      [[ -r "$host_auth" ]] || {
        echo "Host Xauthority is not readable." >&2
        exit 1
      }

      gui_auth="$(mktemp /tmp/lcas-xauth.XXXXXX)"
      chmod 600 "$gui_auth"

      trap 'rm -f "$gui_auth"' EXIT

      xauth -f "$host_auth" nlist "$DISPLAY" |
        sed 's/^..../ffff/' |
        xauth -f "$gui_auth" nmerge -

      [[ -s "$gui_auth" ]] || {
        echo "Failed to prepare X11 authorization." >&2
        exit 1
      }

      args+=(
        -e "DISPLAY=$DISPLAY"
        -e XAUTHORITY=/tmp/lcas.Xauthority
        -e QT_X11_NO_MITSHM=1
        -v /tmp/.X11-unix:/tmp/.X11-unix:ro
        -v "$gui_auth:/tmp/lcas.Xauthority:ro"
      )

      echo "GUI mode enabled for DISPLAY=$DISPLAY"
      echo "Network isolation retained."
    fi

    if [[ "$1" == verify ]]; then
      docker run "${args[@]}" --entrypoint /bin/bash "$image" -c '
        set -eo pipefail
        source /opt/ros/humble/setup.bash

        if [[ "$LCAS_INTEGRATED" == 1 ]]; then
          source /ws/install/local_setup.bash

          for p in aubo_description aubo_dashboard_msgs aubo_msgs aubo_ros2_driver; do
            prefix="$(ros2 pkg prefix "$p")"
            [[ "$prefix" == "/ws/install/$p" ]]
            echo "$p: $prefix"
          done

          links="$(ldd /ws/install/aubo_ros2_driver/lib/libaubo_robot_driver_plugin.so)"
          printf "%s\\n" "$links"

          if grep -q "not found" <<< "$links"; then
            exit 1
          fi

          grep -Fq "/opt/aubo-sdk/lib/libaubo_sdk.so" <<< "$links"
          echo "PASS: AUBO package and SDK linkage checks"
        fi

        for p in moveit_ros_move_group moveit_servo controller_manager joint_trajectory_controller rviz2; do ros2 pkg prefix "$p"; done
        python3 -c "import ctypes as c; d=c.CDLL(\"libcuda.so.1\"); n=c.c_int(); rc=d.cuInit(0); assert rc==0, rc; rc=d.cuDeviceGetCount(c.byref(n)); assert rc==0 and n.value>0, (rc,n.value); print(\"CUDA device count:\",n.value)"
        echo "ROS package discovery and CUDA smoke checks passed."
      '
    else
      docker run "${args[@]}" -it -v "$root:/workspaces/lcas" -w /workspaces/lcas --entrypoint /bin/bash "$image" -c 'source /opt/ros/humble/setup.bash && { [[ "$LCAS_INTEGRATED" == 0 ]] || source /ws/install/local_setup.bash; } && exec bash --noprofile --norc -i'
    fi
    ;;
  *) echo "Usage: $0 base|image|verify|shell|integrated-verify|integrated-shell|integrated-shell-gui" >&2; exit 2 ;;
esac
