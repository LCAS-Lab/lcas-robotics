#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
old=lcas-aubo-ros2:humble-arm64
old_id=sha256:ae21348e9864d00cc72717292a01046ce3dd9fcb4bd0176b48dc2afd012202f1
candidate=lcas-aubo-baseline:humble-arm64-candidate
revision=cc6158da0cd224f5bf6a5b96f0e9012e8d6ff371
description=e094857c2918d9d6f5c4341dcb8f63e8f30d5215
sdk_hash=ae4156094e278d18f412c27e3c90eee45b57e7f01abc39addc6206e330d8f0c1
src="$root/vendor_ws/src/aubo_ros2_driver"
case "${1:-}" in
  inspect)
    actual="$(docker image inspect "$old" --format '{{.Id}}')"
    docker image inspect "$old" --format 'ID={{.Id}} Architecture={{.Architecture}} Created={{.Created}}'
    [[ "$actual" == "$old_id" ]] || { echo 'Historical image identity differs.' >&2; exit 1; }
    echo 'Historical image identity matches; this does not qualify embedded driver source.'
    ;;
  image|integrated-image)
    dockerfile=Dockerfile.aubo
    arch=arm64
    build_args=()

    if [[ "$1" == integrated-image ]]; then
      case "$(uname -m)" in
        aarch64)
          arch=arm64
          sdk_arch=aarch64
          ;;
        x86_64)
          arch=amd64
          sdk_arch=x86_64
          sdk_hash=b76fc5024c4e2a91a6b55e4217ce326a3c263ae53091526eedce3eab46609e80
          ;;
        *)
          echo 'Unsupported native architecture.' >&2
          exit 1
          ;;
      esac

      base="lcas-robotics:isaac-3.2-$arch"
      candidate="lcas-robotics:aubo-isaac-3.2-$arch-candidate"
      dockerfile=Dockerfile.integrated
      sdk_root="aubo_sdk-0.24.1-rc.3-Linux_${sdk_arch}+318754d"

      docker image inspect "$base" >/dev/null

      build_args=(
        --build-arg "BASE_IMAGE=$base"
        --build-arg "SDK_SHA256=$sdk_hash"
        --build-arg "SDK_ROOT=$sdk_root"
      )
    else
      [[ "$(uname -m)" == aarch64 ]] || {
        echo 'Standalone baseline requires native ARM64.' >&2
        exit 1
      }
    fi

    printf 'Architecture: %s\n' "$arch"
    printf 'Candidate: %s\n' "$candidate"
    [[ "$(git -C "$src" rev-parse HEAD)" == "$revision" ]] || { echo 'Run make fetch-vendor and check the pinned revision.' >&2; exit 1; }
    [[ "$(git -C "$src/aubo_description" rev-parse HEAD)" == "$description" ]] || { echo 'Description submodule is not at the pinned revision.' >&2; exit 1; }
    [[ -z "$(git -C "$src" status --porcelain --ignore-submodules=none)" ]] || { echo 'Vendor checkout is dirty.' >&2; exit 1; }
    sdk="${AUBO_SDK_ARCHIVE:?Set AUBO_SDK_ARCHIVE to the authorized vendor SDK ZIP path}"
    [[ -f "$sdk" ]] || { echo 'SDK archive missing.' >&2; exit 1; }
    [[ "$(sha256sum "$sdk" | cut -d' ' -f1)" == "$sdk_hash" ]] || { echo 'SDK checksum mismatch.' >&2; exit 1; }
    context="$(mktemp -d)"
    trap 'rm -rf -- "$context"' EXIT
    mkdir -p "$context/src/aubo_description"
    # Export pinned tracked files only.
    git -C "$src" archive HEAD | tar -xf - -C "$context/src"
    git -C "$src/aubo_description" archive HEAD | tar -xf - -C "$context/src/aubo_description"
    # Fail closed for unresolved LFS pointer files rather than silently building invalid assets.
    if grep -rlIxF 'version https://git-lfs.github.com/spec/v1' "$context/src" > "$context/lfs-pointers.txt"; then
      echo 'LFS pointers in exported source: inspect and qualify an LFS-aware export.' >&2; exit 1
    else
      rc=$?
      [[ "$rc" == 1 ]] || { echo 'LFS pointer scan failed.' >&2; exit 1; }
    fi
    rm -f "$context/lfs-pointers.txt"
    cp -- "$sdk" "$context/sdk.zip"
    cp "$root/docker/$dockerfile" "$context/Dockerfile"
    docker build --pull=false --platform "linux/$arch" \
      "${build_args[@]}" -t "$candidate" "$context"
    docker image inspect "$candidate" --format '{{.Id}}'
    ;;
  verify|shell)
    docker image inspect "$candidate" >/dev/null
    args=(--rm --network none -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=72 --entrypoint /bin/bash)
    if [[ "$1" == verify ]]; then
      docker run "${args[@]}" "$candidate" -c '
        set -eo pipefail
        source /opt/ros/humble/setup.bash
        source /ws/install/local_setup.bash
        for p in aubo_description aubo_dashboard_msgs aubo_msgs aubo_ros2_driver; do
          prefix="$(ros2 pkg prefix "$p")"
          [[ "$prefix" == "/ws/install/$p" ]]
          echo "$p: $prefix"
        done
        ros2 pkg executables aubo_ros2_driver
        links="$(ldd /ws/install/aubo_ros2_driver/lib/libaubo_robot_driver_plugin.so)"
        printf "%s\n" "$links"
        if grep -q "not found" <<< "$links"; then exit 1; fi
        echo "Package and shared library smoke checks passed; no robot operation performed."
      '
    else
      docker run "${args[@]}" -it "$candidate" -c 'source /opt/ros/humble/setup.bash && source /ws/install/local_setup.bash && exec bash --noprofile --norc -i'
    fi
    ;;
  *) echo "Usage: $0 inspect|image|integrated-image|verify|shell" >&2; exit 2 ;;
esac
