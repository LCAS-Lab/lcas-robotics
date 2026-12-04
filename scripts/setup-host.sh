#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
venv="$HOME/.venvs/lcas-tools"
if [[ "$EUID" == 0 ]]; then
  echo 'Run as your normal user, not with sudo.' >&2
  exit 1
fi
command -v python3 >/dev/null || { echo 'Install python3 and python3-venv first.' >&2; exit 1; }
if [[ ! -e "$venv" ]]; then
  python3 -m venv "$venv"
elif [[ ! -f "$venv/pyvenv.cfg" || ! -x "$venv/bin/python" ]]; then
  echo "Not a usable Python virtual environment: $venv" >&2
  exit 1
fi
"$venv/bin/python" -m pip install -r "$root/requirements-host.txt"
"$venv/bin/python" -m pip check
"$venv/bin/python" -c 'from importlib.metadata import version; print("vcstool=" + version("vcstool")); print("PyYAML=" + version("PyYAML"))'
printf '\nActivate in your current shell (and each new terminal):\n  source %q\n' "$venv/bin/activate"
