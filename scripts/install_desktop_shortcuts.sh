#!/usr/bin/env bash
# 安装或卸载 Jetson 桌面 6 个导航与录包快捷方式（2D 待全栈冷启动验收后再开放）。
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEFAULT_PROJECT_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

DESKTOP_DIR=""
PROJECT_ROOT="${DEFAULT_PROJECT_ROOT}"
UNINSTALL=false

usage() {
    cat >&2 <<EOF
用法: $0 [--desktop-dir <目录>] [--project-root <项目根目录>] [--uninstall]
EOF
    exit 2
}

while (( $# > 0 )); do
    case "$1" in
        --desktop-dir)
            (( $# >= 2 )) || usage
            DESKTOP_DIR="$2"
            shift 2
            ;;
        --project-root)
            (( $# >= 2 )) || usage
            PROJECT_ROOT="$(cd "$2" && pwd)"
            shift 2
            ;;
        --uninstall)
            UNINSTALL=true
            shift
            ;;
        -h|--help)
            usage
            ;;
        *)
            usage
            ;;
    esac
done

resolve_desktop_dir() {
    if [[ -n "${DESKTOP_DIR}" ]]; then
        printf '%s\n' "${DESKTOP_DIR}"
        return 0
    fi
    if command -v xdg-user-dir >/dev/null 2>&1; then
        local xdg_dir
        xdg_dir="$(xdg-user-dir DESKTOP 2>/dev/null || true)"
        if [[ -n "${xdg_dir}" && "${xdg_dir}" != "${HOME}" && -d "${xdg_dir}" ]]; then
            printf '%s\n' "${xdg_dir}"
            return 0
        fi
    fi
    for candidate in "${HOME}/Desktop" "${HOME}/桌面"; do
        if [[ -d "${candidate}" ]]; then
            printf '%s\n' "${candidate}"
            return 0
        fi
    done
    echo "无法自动定位桌面目录（xdg-user-dir DESKTOP / ~/Desktop / ~/桌面 均不存在），请用 --desktop-dir 指定。" >&2
    return 1
}

TARGET_DESKTOP="$(resolve_desktop_dir)"
mkdir -p "${TARGET_DESKTOP}"
WRAPPER="${PROJECT_ROOT}/scripts/lib/desktop_terminal_wrapper.sh"

if [[ ! -x "${WRAPPER}" ]]; then
    echo "找不到可执行包装脚本: ${WRAPPER}" >&2
    exit 1
fi

SHORTCUT_FILES=(
    "00-nav-status.desktop"
    "01-start-25d-height-obstacle.desktop"
    "02-start-25d-height-jump.desktop"
    "03-stop-all-navigation.desktop"
    "04-record-bag-start.desktop"
    "05-record-bag-stop-verify.desktop"
)

if "${UNINSTALL}"; then
    for fname in "${SHORTCUT_FILES[@]}"; do
        rm -f "${TARGET_DESKTOP}/${fname}"
    done
    echo "已从 ${TARGET_DESKTOP} 移除 6 个导航与录包快捷方式。"
    exit 0
fi

write_shortcut() {
    local filename="$1"
    local display_name="$2"
    local comment="$3"
    local icon="$4"
    local tag="$5"
    shift 5
    local args_str=""
    local arg
    for arg in "$@"; do
        printf -v args_str '%s %q' "${args_str}" "${arg}"
    done

    local path="${TARGET_DESKTOP}/${filename}"
    cat > "${path}" <<EOF
[Desktop Entry]
Version=1.0
Type=Application
Terminal=false
Name=${display_name}
Name[zh_CN]=${display_name}
Comment=${comment}
Icon=${icon}
Exec=gnome-terminal --window --title="${display_name}" -- ${WRAPPER} ${tag}${args_str}
Categories=Utility;Robotics;
EOF
    chmod 0755 "${path}"
}

write_shortcut \
    "00-nav-status.desktop" \
    "00 查看导航与录包状态" \
    "查看当前导航模式、生命周期节点、/cmd_vel 发布者、录包与磁盘余量" \
    "utilities-system-monitor" \
    "status" \
    status

write_shortcut \
    "01-start-25d-height-obstacle.desktop" \
    "01 启动2.5D导航 (HeightObstacle)" \
    "互斥检查后启动 LIVO + 高程图 + HeightObstacle 导航栈并校验就绪" \
    "media-playback-start" \
    "start_height_obstacle" \
    start height_obstacle

write_shortcut \
    "02-start-25d-height-jump.desktop" \
    "02 启动2.5D导航 (HeightJump)" \
    "互斥检查后启动 LIVO + 高程图 + HeightJump 导航栈并校验就绪" \
    "media-seek-forward" \
    "start_height_jump" \
    start height_jump

write_shortcut \
    "03-stop-all-navigation.desktop" \
    "03 一键停止全部导航栈" \
    "最高优先级：无确认直接安全取消目标、确认零速、独立收尾录包并关闭全栈" \
    "process-stop" \
    "stop_all" \
    stop

write_shortcut \
    "04-record-bag-start.desktop" \
    "04 开始录包" \
    "自动绑定当前激活模式话题集、预检数据流并开始受管 rosbag 录制" \
    "media-record" \
    "record_start" \
    record start

write_shortcut \
    "05-record-bag-stop-verify.desktop" \
    "05 停止录包并自动验包" \
    "SIGINT 优雅停录并自动输出文件完整性、数据可分析性、异常快检三栏报告" \
    "document-properties" \
    "record_stop" \
    record stop

GIO_WARN=0
if command -v gio >/dev/null 2>&1; then
    for fname in "${SHORTCUT_FILES[@]}"; do
        if ! gio set "${TARGET_DESKTOP}/${fname}" metadata::trusted true >/dev/null 2>&1; then
            GIO_WARN=1
        fi
    done
else
    GIO_WARN=1
fi

echo "已安装 6 个桌面快捷方式到: ${TARGET_DESKTOP}"
echo "（注：2D 模式尚未完成冷启动全栈验收，按安全规范暂不安装 2D 启动图标。）"
if (( GIO_WARN )); then
    echo "提示：当前会话无桌面 DBus/GVFS 上下文，gio metadata::trusted 未能自动写入。" >&2
    echo "      首次在 Jetson 桌面双击图标时，请右键图标选择「允许启动 (Allow Launching)」，或在桌面终端重跑本脚本。" >&2
fi
