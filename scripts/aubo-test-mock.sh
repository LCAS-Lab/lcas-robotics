#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
case "${1:-standalone}" in
  standalone)
    candidate=lcas-aubo-baseline:humble-arm64-candidate ;;
  integrated)
    candidate=lcas-robotics:aubo-isaac-3.2-arm64-candidate ;;
  *)
    echo "Usage: $0 [standalone|integrated]" >&2
    exit 2 ;;
esac
image_id="$(docker image inspect "$candidate" --format '{{.Id}}')"
printf 'Mock candidate image: %s\n' "$image_id"
docker run --rm --network none --cap-drop ALL --security-opt no-new-privileges \
    -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=72 \
    --mount "type=bind,source=$root/scripts/aubo-test-mock.py,target=/tmp/aubo-test-mock.py,readonly" \
    --entrypoint /bin/bash "$image_id" -c '
      set -eo pipefail
      source /opt/ros/humble/setup.bash
      source /ws/install/local_setup.bash
      exec python3 /tmp/aubo-test-mock.py
    '
