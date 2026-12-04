#!/usr/bin/env bash
set -euo pipefail
printf '\n=== Architecture and kernel ===\n'
uname -m
uname -r
cat /etc/os-release
printf '\n=== Jetson Linux / JetPack ===\n'
if [[ -r /etc/nv_tegra_release ]]; then cat /etc/nv_tegra_release; fi
if command -v dpkg-query >/dev/null; then
  dpkg-query -W 'nvidia-l4t-core' 'nvidia-jetpack*' 'nvidia-container*' 2>/dev/null || true
fi
printf '\n=== Storage and tools ===\n'
df -h . /
for cmd in git vcs docker make python3; do
  if command -v "$cmd" >/dev/null; then command -v "$cmd"; else echo "Missing: $cmd"; fi
done
if command -v git >/dev/null; then git lfs version || true; fi
if command -v docker >/dev/null; then
  docker --version
  docker info --format '{{json .Runtimes}}' || true
  docker image ls || true
fi
if command -v nvidia-smi >/dev/null; then nvidia-smi || true; fi
printf '\nInventory only: review compatibility before building.\n'
