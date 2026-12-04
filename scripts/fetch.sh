#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
case "${1:-}" in
  isaac) manifest=isaac; name=isaac_ros_common ;;
  vendor) manifest=vendor; name=aubo_ros2_driver ;;
  *) echo "Usage: $0 isaac|vendor" >&2; exit 2 ;;
esac
command -v vcs >/dev/null || { echo 'Install vcstool on the host first.' >&2; exit 1; }
git lfs version >/dev/null
file="$root/manifests/$manifest.repos"
expected="$(python3 -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["repositories"][sys.argv[2]]["version"])' "$file" "$name")"
dest="$root/vendor_ws/src/$name"
if [[ ! -e "$dest" ]]; then
  vcs import "$root/vendor_ws/src" < "$file"
fi
[[ -d "$dest/.git" || -f "$dest/.git" ]] || { echo "Not a standalone Git checkout: $dest" >&2; exit 1; }
actual="$(git -C "$dest" rev-parse HEAD)"
[[ "$actual" == "$expected" ]] || { echo "Unexpected revision in $dest; refusing to change it." >&2; exit 1; }
[[ -z "$(git -C "$dest" status --porcelain --ignore-submodules=none)" ]] || { echo "Dirty checkout: $dest" >&2; exit 1; }
git -C "$dest" lfs pull
git -C "$dest" submodule update --init --recursive
git -C "$dest" status --short
printf 'Pinned checkout: %s %s\n' "$name" "$actual"
