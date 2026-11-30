#!/usr/bin/env bash
set -euo pipefail

usage() {
    echo "用法：$0 {start|stop} {2d|draw} [手绘模式的 Nav2 参数文件名.yaml]" >&2
    exit 2
}

case "${2:-}" in
    2d)   profile=with_tf ;;
    draw) profile=draw_path ;;
    *)    usage ;;
esac

source "$(dirname -- "$(realpath -- "${BASH_SOURCE[0]}")")/lib/navigation_session.bash"
case "${1:-}" in
    start)
        if (( $# != 2 )) && ! [[ $# == 3 && $profile == draw_path ]]; then usage; fi
        project_root=$(cd "$(dirname -- "$0")/.." && pwd)
        start_navigation_session "$profile" "$project_root" "${@:3}"
        ;;
    stop)
        (( $# == 2 )) || usage
        stop_navigation_session "$profile"
        ;;
    *) usage ;;
esac
