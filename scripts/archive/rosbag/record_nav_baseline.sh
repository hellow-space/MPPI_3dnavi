#!/usr/bin/env bash
set -euo pipefail
PROJECT_ROOT=$(cd "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)
source "$PROJECT_ROOT/nav_experiment_toolkit/scripts/lib/record_baseline.bash" compact "$PROJECT_ROOT/rosbag_recording/bags/nav_baseline"
