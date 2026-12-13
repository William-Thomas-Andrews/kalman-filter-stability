#!/usr/bin/env bash
# Usage:
#   ./run.sh [args...]                 run the C++ executable
#   ./run.sh cpp [args...]             same as above
set -euo pipefail
cd "$(dirname "$0")"

mode="${1:-cpp}"
[[ $# -gt 0 ]] && shift

case "$mode" in
  cpp)
    [[ -x build/bin/kfstab ]] || ./build.sh
    build/bin/kfstab "$@"
    ;;
  *)
    [[ -x build/bin/kfstab ]] || ./build.sh
    build/bin/kfstab "$mode" "$@"
    ;;
esac
