#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR=$(cd "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
ROOT_DIR=$(cd "$SCRIPT_DIR/.." && pwd)
source "$SCRIPT_DIR/lib/record_baseline.bash" standard "$ROOT_DIR/bags/nav_baseline"
