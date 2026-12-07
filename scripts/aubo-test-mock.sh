#!/usr/bin/env bash
# Compatibility entrypoint; implementation lives under tests/mock.
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec bash "$root/tests/mock/run.sh" "$@"
